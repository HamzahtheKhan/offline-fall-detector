#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/sync.h"
#include "hardware/structs/ioqspi.h"
#include "hardware/structs/sio.h"

#define MIC_GPIO        26  // Physical Pin 31 to ADC0
#define MIC_ADC_CH      0 
#define BUZZER_GPIO     15  // Physical Pin 20 to Buzzer

#define ADC_CLK_DIV     6000.f
#define FRAME_SAMPLES   1024
#define ADC_VRF         3.3f
#define ADC_FULL_SCALE  4096.0f 

static uint16_t dma_buf_a[FRAME_SAMPLES];
static uint16_t dma_buf_b[FRAME_SAMPLES];

static int dma_chan;
static dma_channel_config dma_cfg;

// Runtime baseline & threshold states
static float dc_baseline_counts = 2048.0f; // Expected ~1.65V idle (~2048 counts)
static float noise_rms_floor    = 15.0f;   // Ambient room RMS in ADC counts
static float impact_multiplier  = 4.0f;    // Trigger threshold above ambient RMS

// Read onboard BOOTSEL button safely from SRAM while pausing XIP flash access
bool __no_inline_not_in_flash_func(read_bootsel_button)(void) {
    const uint CS_PIN_INDEX = 1; // QSPI SS sits on index 1 on RP2040 & RP2350
    uint32_t flags = save_and_disable_interrupts();

    // Float QSPI CS high temporarily so button pull-down can be sampled
    hw_write_masked(&ioqspi_hw->io[CS_PIN_INDEX].ctrl,
                    GPIO_OVERRIDE_LOW << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB,
                    IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS);

    for (volatile int i = 0; i < 1000; ++i) {
        //tight_loop_contents();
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
static void capture_dma_frame(uint16_t *dest) {
    adc_fifo_drain();
    adc_run(false);

    dma_channel_configure(
        dma_chan,
        &dma_cfg,
        dest,           // Write address in SRAM
        &adc_hw->fifo,  // Read from ADC FIFO
        FRAME_SAMPLES,  // 1024 x 12-bit samples
        true            // Start DMA immediately
    );

    adc_run(true);
    dma_channel_wait_for_finish_blocking(dma_chan);
    adc_run(false);
}

// Measure quiet room for ~2 seconds (16 frames) to lock DC bias & ambient RMS
static void calibrate_room_baseline(void) {
    gpio_put(BUZZER_GPIO, 0); // Guarantee piezo is silent during calibration
    printf("\n[CAL] Measuring quiet room baseline for 2 seconds... Stay quiet.\n");
    stdio_flush();

    double sum_mean = 0.0;
    double sum_rms  = 0.0;
    const int cal_frames = 16;

    for (int f = 0; f < cal_frames; f++) {
        capture_dma_frame(dma_buf_a);

        double frame_sum = 0.0;
        for (int i = 0; i < FRAME_SAMPLES; i++) {
            frame_sum += (dma_buf_a[i] & 0x0FFF);
        }
        double mean = frame_sum / FRAME_SAMPLES;

        double sq_sum = 0.0;
        for (int i = 0; i < FRAME_SAMPLES; i++) {
            double centered = (double)(dma_buf_a[i] & 0x0FFF) - mean;
            sq_sum += centered * centered;
        }
        sum_mean += mean;
        sum_rms  += sqrt(sq_sum / FRAME_SAMPLES);
    }

    dc_baseline_counts = (float)(sum_mean / cal_frames);
    noise_rms_floor    = (float)(sum_rms / cal_frames);
    if (noise_rms_floor < 6.0f) {
        noise_rms_floor = 6.0f; // Guard against overly sensitive floor
    }

    float baseline_volts = (dc_baseline_counts / ADC_FULL_SCALE) * ADC_VRF;
    printf("[CAL] Done! DC Bias: %.1f counts (%.3f V) | Ambient RMS: %.1f counts\n\n",
           dc_baseline_counts, baseline_volts, noise_rms_floor);
    stdio_flush();
}

int main(void) {
    stdio_init_all();

    // Initialize Leo Sales Piezo Buzzer pin (LOW = silent)
    gpio_init(BUZZER_GPIO);
    gpio_set_dir(BUZZER_GPIO, GPIO_OUT);
    gpio_put(BUZZER_GPIO, 0);

    // Wait up to 3 seconds for USB serial monitor, then double-chirp piezo
    for (int i = 0; i < 30 && !stdio_usb_connected(); i++) {
        sleep_ms(100);
    }
    gpio_put(BUZZER_GPIO, 1);
    sleep_ms(80);
    gpio_put(BUZZER_GPIO, 0);
    sleep_ms(80);
    gpio_put(BUZZER_GPIO, 1);
    sleep_ms(80);
    gpio_put(BUZZER_GPIO, 0);

    printf("\n=== Pico 2W (RP2350) Acoustic Fall Detector: Phase 1 Test ===\n");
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
    calibrate_room_baseline();

    uint16_t *active_buf = dma_buf_a;
    uint32_t mute_until_ms = 0;
    uint32_t frame_counter = 0;

    while (true) {
        // Check BOOTSEL button between DMA transfers
        if (read_bootsel_button()) {
            gpio_put(BUZZER_GPIO, 0);
            uint32_t press_start = to_ms_since_boot(get_absolute_time());
            while (read_bootsel_button()) {
                sleep_ms(20);
            }
            uint32_t held_ms = to_ms_since_boot(get_absolute_time()) - press_start;
            if (held_ms >= 1500) {
                calibrate_room_baseline();
            } else {
                mute_until_ms = to_ms_since_boot(get_absolute_time()) + 5000;
                printf("[MUTE] False-alarm mute active for 5 seconds.\n");
                stdio_flush();
            }
        }

        // Capture 128 ms of 8 kHz audio via DMA
        capture_dma_frame(active_buf);
        active_buf = (active_buf == dma_buf_a) ? dma_buf_b : dma_buf_a;
        uint16_t *ready_buf = (active_buf == dma_buf_a) ? dma_buf_b : dma_buf_a;

        // Compute frame DC mean, peak-to-peak swing, and AC RMS energy
        uint16_t min_v = 4095, max_v = 0;
        double sum = 0.0;
        float peak_sub_rms = 0.0f;

        const int sub_len = 256;
        for (int blk = 0; blk < FRAME_SAMPLES; blk += sub_len) {
            double sq_sum = 0.0;
            for (int i = blk; i < blk + sub_len; i++) {
                uint16_t s = ready_buf[i] & 0x0FFF;
                if (s < min_v) min_v = s;
                if (s > max_v) max_v = s;
                sum += s;
                float ac = (float)s - dc_baseline_counts;
                sq_sum += (double)(ac * ac);
            }
            float sub_rms = sqrtf((float) (sq_sum / sub_len));
            if (sub_rms > peak_sub_rms) {
                peak_sub_rms = sub_rms;
            }    
        }

        float mean_counts = (float)(sum / FRAME_SAMPLES);
        float mean_volts  = (mean_counts / ADC_FULL_SCALE) * ADC_VRF;
        //float rms_counts  = sqrtf((float)(sq_sum / FRAME_SAMPLES));
        uint16_t p2p      = max_v - min_v;

        uint32_t now_ms = to_ms_since_boot(get_absolute_time());
        bool is_muted   = (now_ms < mute_until_ms);

        // Print telemetry every ~500 ms (every 4th frame)
        if ((++frame_counter % 4) == 0) {
            printf("DC: %6.1f (%5.3f V) | PeakRMS: %6.1f | P2P: %4u | Thr: %5.1f %s\n",
                   mean_counts, mean_volts, peak_sub_rms, p2p,
                   noise_rms_floor * impact_multiplier,
                   is_muted ? "[MUTED]" : "");
            stdio_flush();
        }

        // Transient impact trigger test (mutes ADC automatically while buzzing)
        if (!is_muted && peak_sub_rms > (noise_rms_floor * impact_multiplier) && p2p > 600) {
            printf(">>> [IMPACT TRIGGER] PeakRMS=%.1f, P2P=%u! Chirping buzzer & pausing\n",
                   peak_sub_rms, p2p);
            stdio_flush();
            gpio_put(BUZZER_GPIO, 1);
            sleep_ms(350);
            gpio_put(BUZZER_GPIO, 0);
            // Wait 1.5s for room echo & piezo ring-down before resuming ADC DMA
            sleep_ms(1500);
        }
    }
}