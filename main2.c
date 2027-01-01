#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/stdio.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/sync.h"
#include "hardware/structs/ioqspi.h"
#include "hardware/structs/sio.h"

#define MIC_GPIO        26  // Physical Pin 31 to ADC0
#define MIC_ADC_CH      0 
#define BUZZER_GPIO     15  // Physical Pin 20 to Buzzer

// 8 kHz DMA audio (48 Mhz ADC clock / 6000 = 8000 samples/sec)
#define ADC_CLK_DIV     6000.f
#define SUB_SAMPLES     256  // 32 ms DMA block
#define RING_BLOCKS     32   // 32 * 256 = 8192 samples (1.024 s ring)   
#define CLIP_SAMPLES    8000 // Exact 1.000 s WAV payload
#define PRE_BLOCKS      7    // 7 * 32 ms = 224 ms pre-impact
#define POST_BLOCKS     24   // 24 * 32 ms = 768 ms post-impact

#define ADC_VRF         3.3f
#define ADC_FULL_SCALE  4096.0f 

//Phase 2 Code 
static uint16_t ring_buf[RING_BLOCKS][SUB_SAMPLES];
static uint16_t tx_clip[CLIP_SAMPLES];

static int dma_chan;
static dma_channel_config dma_cfg;

// Runtime baseline & threshold states
static float dc_baseline_counts = 2048.0f; // Expected ~1.65V idle (~2048 counts)
static float noise_rms_floor    = 65.0f;   // Ambient room RMS in ADC counts
static float impact_multiplier  = 2.5f;    // Trigger threshold above ambient RMS

// Read onboard BOOTSEL button safely from SRAM while pausing XIP flash access
bool __no_inline_not_in_flash_func(read_bootsel_button)(void) {
    const uint CS_PIN_INDEX = 1; // QSPI SS sits on index 1 on RP2040 & RP2350
    uint32_t flags = save_and_disable_interrupts();

    // Float QSPI CS high temporarily so button pull-down can be sampled
    hw_write_masked(&ioqspi_hw->io[CS_PIN_INDEX].ctrl,
                    GPIO_OVERRIDE_LOW << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB,
                    IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS);

    for (volatile int i = 0; i < 1000; ++i) {
    }

    // Active-low: button pressed pulls QSPI_SS to 0
#ifdef SIO_GPIO_HI_IN_QSPI_CSN_BITS
    const uint32_t cs_bit = SIO_GPIO_HI_IN_QSPI_CSN_BITS;
#else
    const uint32_t cs_bit = (1u << 1);
#endif
    bool pressed = !(sio_hw->gpio_hi_in & cs_bit);

    // Restore normal flash CS control before returning to flash code
    hw_write_masked(&ioqspi_hw->io[CS_PIN_INDEX].ctrl,
                    GPIO_OVERRIDE_NORMAL << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB,
                    IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS);

    restore_interrupts(flags);
    return pressed;
}

// Capture one blocking DMA frame of 1024 samples (128 ms)
static void capture_sub_block(uint16_t *dest) {
    adc_fifo_drain();
    adc_run(false);

    dma_channel_configure(
        dma_chan,
        &dma_cfg,
        dest,           // Write address in SRAM
        &adc_hw->fifo,  // Read from ADC FIFO
        SUB_SAMPLES,
        true            // Start DMA immediately
    );

    adc_run(true);
    dma_channel_wait_for_finish_blocking(dma_chan);
    adc_run(false);
}

static void analyze_block(const uint16_t *blk, float *out_mean, float *out_rms, uint16_t *out_p2p) {
    uint16_t min_v = 4095, max_v = 0;
    double sum = 0.0, sq_sum = 0.0;

    for (int i = 0; i < SUB_SAMPLES; i++) {
        uint16_t s = blk[i] & 0x0FFF;
        if(s < min_v) min_v = s;
        if(s > max_v) max_v = s;
        sum += s;
        float ac = (float) s - dc_baseline_counts;
        sq_sum += (double) (ac * ac);
    }

    *out_mean = (float) (sum / SUB_SAMPLES);
    *out_rms = sqrtf((float) (sq_sum / SUB_SAMPLES));
    *out_p2p = max_v - min_v;
}

// Measure quiet room for ~2 seconds (16 frames) to lock DC bias & ambient RMS
static void calibrate_room_baseline(bool verbose) {
    gpio_put(BUZZER_GPIO, 0); // Guarantee piezo is silent during calibration
    if (verbose) {
    printf("\n[CAL] Measuring quiet room baseline for 2 seconds... Stay quiet.\n");
    stdio_flush();
    }

    double sum_mean = 0.0;
    float max_cal_rms  = 0.0f;
    const int cal_blocks = 64; // 64 * 32 ms = 2.048 seconds

    for (int b = 0; b < cal_blocks; b++) {
        capture_sub_block(ring_buf[0]);
        
        double b_sum = 0.0;
        for (int i = 0; i < SUB_SAMPLES; i++) {
            b_sum += (ring_buf[0][i] & 0x0FFF);
        }
        double b_mean = b_sum / SUB_SAMPLES;
        
        double sq_sum = 0.0;
        for (int i = 0; i < SUB_SAMPLES; i++) {
            double centered = (double)(ring_buf[0][i] & 0x0FFF) - b_mean;
            sq_sum += centered * centered;
        }
        float b_rms = sqrtf((float)(sq_sum / SUB_SAMPLES));
        sum_mean += b_mean;
        if(b_rms > max_cal_rms) {
            max_cal_rms = b_rms;
        }
    }

    dc_baseline_counts = (float)(sum_mean / cal_blocks);
    noise_rms_floor = (max_cal_rms < 10.0f) ? 10.0f : max_cal_rms;
    if (verbose) {
        float baseline_volts = (dc_baseline_counts / ADC_FULL_SCALE) * ADC_VRF;
        printf("[CAL] Done! DC Bias: %.1f counts (%.3f V) | Idle PeakRMS: %.1f counts\n\n",
           dc_baseline_counts, baseline_volts, noise_rms_floor);
        stdio_flush();
    }
}

static void send_raw_bytes(const void *data, size_t len) {
    const char *p = (const char *) data;
    while (len > 0) {
        size_t chunk = (len > 512) ? 512 : len;
        stdio_put_string(p, (int) chunk, false, false);
        stdio_flush();
        p += chunk;
        len -= chunk;
    }
}

static void transmit_clip_from_ring(int start_blk) {
    uint16_t clip_min = 4095, clip_max = 0;
    int idx = 0;

    for (int b = 0; b < RING_BLOCKS && idx < CLIP_SAMPLES; b++) {
        int blk_i = (start_blk + b) % RING_BLOCKS;
        for(int s = 0; s < SUB_SAMPLES && idx < CLIP_SAMPLES; s++) {
            uint16_t val = ring_buf[blk_i][s] & 0x0FFF;
            if(val < clip_min) clip_min = val;
            if(val > clip_max) clip_max = val;
            tx_clip[idx++] = val;
        }  
    }

    uint16_t header_meta[3] = {clip_min, clip_max, (uint16_t)(dc_baseline_counts + 0.5f)};

    send_raw_bytes("AUD1", 4);
    send_raw_bytes(header_meta, sizeof(header_meta));
    send_raw_bytes(tx_clip, sizeof(tx_clip));
    send_raw_bytes("END1", 4);
}

int main(void) {
    stdio_init_all();
    // Disabling \n to \r\n for integrity of raw binary ADC bytes
    stdio_set_translate_crlf(&stdio_usb, false); 

    // Initialize Leo Sales Piezo Buzzer pin (LOW = silent)
    gpio_init(BUZZER_GPIO);
    gpio_set_dir(BUZZER_GPIO, GPIO_OUT);
    gpio_put(BUZZER_GPIO, 0);

    // Wait up to 8 seconds for USB serial monitor, then double-chirp piezo
    for (int i = 0; i < 80 && !stdio_usb_connected(); i++) {
        sleep_ms(100);
    }
    gpio_put(BUZZER_GPIO, 1);
    sleep_ms(80);
    gpio_put(BUZZER_GPIO, 0);
    sleep_ms(80);
    gpio_put(BUZZER_GPIO, 1);
    sleep_ms(80);
    gpio_put(BUZZER_GPIO, 0);

    printf("\n=== Pico 2W (RP2350) Acoustic Fall Detector: Phase 2 Recording ===\n");
    stdio_flush();

    // Configure RP2350 ADC0 on GP26 for 8 kHz free-running FIFO output
    adc_init();
    adc_gpio_init(MIC_GPIO);
    adc_select_input(MIC_ADC_CH);
    adc_fifo_setup(
        true,  // Write each conversion to FIFO
        true,  // Enable DMA data request (DREQ)
        1,     // Assert DREQ when at least 1 sample is present
        false, // Disable error bit in bit 15 so raw values stay 0-4095
        false  // Keep full 12-bit resolution (do not shift to 8-bit)
    );
    adc_set_clkdiv(ADC_CLK_DIV);

    // Claim unused DMA channel
    dma_chan = dma_claim_unused_channel(true);
    dma_cfg = dma_channel_get_default_config(dma_chan);
    channel_config_set_transfer_data_size(&dma_cfg, DMA_SIZE_16);
    channel_config_set_read_increment(&dma_cfg, false);
    channel_config_set_write_increment(&dma_cfg, true);
    channel_config_set_dreq(&dma_cfg, DREQ_ADC);

    sleep_ms(300); // Let power rail caps settle after boot chirp
    calibrate_room_baseline(true);

    bool recorder_mode = false;
    int write_blk = 0;
    int sub_count = 0;
    float win_peak_rms = 0.0f;
    uint16_t win_max_p2p = 0;
    float last_mean = 2048.0f;

    uint32_t mute_until_ms = 0;
    bool prev_bootsel = false;
    uint32_t bootsel_start_rms = 0;

    while (true) {
        // Check for incoming Python recorder commands
        int cmd = getchar_timeout_us(0);
        if (cmd == 'S') {
            recorder_mode = true;
            gpio_put(BUZZER_GPIO, 0);
            send_raw_bytes("OK_S", 4);
        } else if (cmd == 'V') {
            recorder_mode = false;
            printf("\n[DEMO] Standalone telemetry mode restored.\n");
            stdio_flush();
        } else if (cmd == 'B') {
            calibrate_room_baseline(!recorder_mode);
            if (recorder_mode) {
                send_raw_bytes("OK_B", 4);
            }
        } else if (cmd == 'C') {
            // 1-second capture for speech_tv and ambient_quiet
            recorder_mode = true;
            gpio_put(BUZZER_GPIO, 0);
            for (int b = 0; b < RING_BLOCKS; b++) {
                capture_sub_block(ring_buf[0]);
            }
            transmit_clip_from_ring(0);
            continue;
        } else if (cmd == 'T') {
            recorder_mode = true;
            gpio_put(BUZZER_GPIO, 0);
            int idx_blk = 0;

            for (int i = 0; i < PRE_BLOCKS; i++) {
                capture_sub_block(ring_buf[idx_blk]);
                idx_blk = (idx_blk + 1) % RING_BLOCKS;
            }

            bool cancelled = false;
            while(true) {
                if(getchar_timeout_us(0) == 'X') {
                    cancelled = true;
                    break;
                }
                capture_sub_block(ring_buf[idx_blk]);
                float m, r;
                uint16_t p2p;
                analyze_block(ring_buf[idx_blk], &m, &r, &p2p);
                idx_blk = (idx_blk + 1) % RING_BLOCKS;

                if(r > (noise_rms_floor * impact_multiplier) && p2p > 600) {
                    for (int post = 0; post < POST_BLOCKS; post++) {
                        capture_sub_block(ring_buf[idx_blk]);
                        idx_blk = (idx_blk + 1) % RING_BLOCKS;
                    }
                    transmit_clip_from_ring(idx_blk);
                    break;
                }
            }
            if(cancelled) {
                send_raw_bytes("CANC", 4);
            }
            continue;
        }
        
        bool bootsel_now = read_bootsel_button();
        uint32_t check_ms = to_ms_since_boot(get_absolute_time());
        // Check BOOTSEL button between DMA transfers
        if (bootsel_now && !prev_bootsel) {
            gpio_put(BUZZER_GPIO, 0);
            bootsel_start_rms = check_ms;
        } else if (!bootsel_now && prev_bootsel) {
           uint32_t held = check_ms - bootsel_start_rms;
            if (held >= 1500) {
                calibrate_room_baseline(!recorder_mode);
            } else if (held >= 50) {
                mute_until_ms = check_ms + 5000;
                printf("[MUTE] False-alarm mute active for 5 seconds.\n");
                stdio_flush();
            }  
        }    
        prev_bootsel = bootsel_now;

        // Capture 128 ms of 8 kHz audio via DMA
        capture_sub_block(ring_buf[write_blk]);
        float b_mean, b_rms;
        uint16_t b_p2p;
        analyze_block(ring_buf[write_blk], &b_mean, &b_rms, &b_p2p);
        write_blk = (write_blk + 1) % RING_BLOCKS;
        
        last_mean = b_mean;
        if(b_rms > win_peak_rms) win_peak_rms = b_rms;
        if(b_p2p > win_max_p2p) win_max_p2p = b_p2p;
        sub_count++;

        if(!recorder_mode) {
            uint16_t now_ms = to_ms_since_boot(get_absolute_time());
            bool is_muted = (now_ms < mute_until_ms);

            if(!is_muted && b_rms > (noise_rms_floor * impact_multiplier) && b_p2p > 600) {
                printf(">>> [IMPACT TRIGGER] PeakRMS=%.1f, P2P=%u! Chirping buzzer & pausing\n",
                   b_rms, b_p2p);
                stdio_flush();
                gpio_put(BUZZER_GPIO, 1);
                sleep_ms(350);
                gpio_put(BUZZER_GPIO, 0);
                // Wait 1.5s for room echo & piezo ring-down before resuming ADC DMA
                sleep_ms(1500);
                win_peak_rms = 0.0f;
                win_max_p2p = 0;
                sub_count = 0;
                continue;
            }

            if(sub_count >= 16) {
                float volts = (last_mean / ADC_FULL_SCALE) * ADC_VRF;
                printf("DC: %6.1f (%5.3f V) | PeakRMS: %6.1f | P2P: %4u | Thr: %5.1f %s\n",
                   last_mean, volts, win_peak_rms, win_max_p2p,
                   noise_rms_floor * impact_multiplier,
                   is_muted ? "[MUTED]" : "");
                   stdio_flush();
                   win_peak_rms = 0.0f;
                   win_max_p2p = 0;
                   sub_count = 0;
            }
        }
    }
}