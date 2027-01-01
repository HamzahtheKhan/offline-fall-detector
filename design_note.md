# Engineering Design Note: Pico 2W Offline Acoustic Fall Detector

This note documents the hardware constraints, firmware-host serial protocol, dataset rules, and quantization math for the RP2350 acoustic fall detector.

## 1. Acoustic Problem and Two-Stage Pipeline

A simple loudness threshold causes too many false alarms. Claps, dropped hardcover books, and slammed doors are often louder than a fall across the room. At the same time, running a neural network on every `32 ms` audio block wastes CPU time when the room is quiet.

To handle both issues, the firmware splits detection into two stages:

* **Stage 1 (Energy Gate):** DMA captures 12-bit ADC samples (`0-4095` counts) at `8,000 Hz` in `32 ms` (`256`-sample) blocks. After startup calibration measures the quiet room floor (`RMS_idle` $\approx 65$ counts), Stage 1 triggers when a block's `PeakRMS` crosses `impact_multiplier` $\times$ `RMS_idle`.

* **Stage 2 (Classifier):** A heavy fall produces a low-frequency floor thud ($50\text{-}350\text{ Hz}$) lasting about $40\text{-}120\text{ ms}$. Sharp objects like keys, claps, and books put most of their energy into higher frequencies ($1\text{-}4\text{ kHz}$) with sharp spikes that die out quickly. Stage 2 uses these frequency and decay differences to separate falls from other loud sounds.

### Hardware Noise Floor and Range

On an unshielded 400-point breadboard, the Pico 2W's `3.3 V` switching regulator adds ripple to the MAX4466 power rail. This creates a steady idle floor of about `65 PeakRMS` (`~290 P2P`).

* **Power Filtering:** Adding `0.1 uF` ceramic and `10 uF` electrolytic capacitors across `3V3(OUT)` and `GND` cuts down rail ripple without needing an external voltage regulator.

* **Working Distance:** With this noise floor, reliable floor-impact detection covers `1.5-3.5 m` (up to `~4 m` on hard floors).

* **Fixed Gain:** Once set, the MAX4466 gain screw is not moved during recording or deployment so that signal levels stay consistent.

## 2. Circular Buffer and USB Protocol (`main2.c`)

To capture the full start of every impact, `main2.c` keeps a rolling buffer of `32 ms` DMA blocks:

* **Pre-Roll:** When Stage 1 triggers in `'T'` mode, the firmware keeps `224 ms` (7 blocks) from before the trigger and records until it has a full `1.000 s` (`8,000`-sample) clip.

* **Packet Format:** Each clip is sent over USB CDC as a raw `16,014`-byte binary packet:

  * `4` bytes: ASCII start marker `"AUD1"`

  * `6` bytes: Metadata (`uint16_t dc_baseline`, `uint16_t p2p`, `uint16_t peak_rms`)

  * `16,000` bytes: `8,000` signed 16-bit PCM samples (`int16_t`, centered 12-bit counts scaled by $\times 16$)

  * `4` bytes: ASCII end marker `"END1"`

### Serial Commands

`record_dataset.py` controls the Pico 2W with single-byte ASCII commands:

* `'S'`: Enter silent recorder mode (mutes buzzer, stops text telemetry, replies `"OK_S"`).

* `'V'`: Return to standalone telemetry and buzzer mode.

* `'B'`: Run a 2-second quiet room calibration (replies `"OK_B"` in silent mode).

* `'T'`: Arm Stage 1 and stream a `1.0 s` packet when an impact occurs.

* `'C'`: Capture and stream `1.0 s` immediately (used for `speech_tv` and `ambient_quiet`).

* `'X'`: Cancel an armed `'T'` wait loop (replies `"CANC"`).

### RP2350 and Windows Serial Issues Solved

1. **Unbuffered Binary Writes:** Using `fwrite(..., stdout)` traps short replies (`"OK_S"`) and packet endings in `newlib`'s `FILE*` buffer when there is no `\n`. Switching to `stdio_put_string(..., false, false)` with `stdio_flush()` and `stdio_set_translate_crlf(&stdio_usb, false)` prevents stalled handshakes and corrupted packets.

2. **Windows DTR Reset:** The Pico SDK USB serial driver does not send data until `DTR=1` is set. Because `pyserial` on Windows defaults `dtr=True` in software, `record_dataset.py` toggles `ser.dtr = False` then `True` and calls `ser.flush()` so Windows sends a fresh DTR signal after VS Code Serial Monitor closes.

3. **QSPI Interrupt Safety:** Reading the onboard `BOOTSEL` button briefly disables CPU interrupts. `main2.c` skips `BOOTSEL` polling while `recorder_mode == true` so USB transfers and DMA are not interrupted.

## 3. Dataset Design

The dataset uses 240 balanced clips (60 per class) so the classifier does not favor one class over another:

| Class | Recorded Sounds | Purpose | 
| ----- | ----- | ----- | 
| `fall_impact` | Towel-wrapped `10-15 lb` weighted backpack dropped on bare floor or rug (`1.5-3.5 m`) | Captures heavy, muffled floor thuds. Table drops are excluded because vibration travels directly through the tabletop into the breadboard. | 
| `sharp_nonfall` | Claps, hardcover books, metal keys, door slams, mug and desk knocks | Hard negatives that cross Stage 1 so the model learns to reject sharp, high-frequency impacts. | 
| `speech_tv` | Normal and loud voices, laughs, shouts, and direct phone or speaker dialogue (`P2P` up to `3,500`) | Ensures loud speech spikes that cross Stage 1 do not trigger alarms. | 
| `ambient_quiet` | Empty room air, fan or HVAC hum, walking footsteps, chair movement | Gives the model examples of the breadboard's normal idle floor and background movement. | 

## 4. Feature Extraction and Symmetric INT8 Quantization

All 32 features are designed so the Python training script (`train_and_quantize.py`) and Phase 3 C code compute the same values. Audio samples are normalized to $[-1.0, +1.0]$ using `((raw12 - DC) / 2048.0)`.

### 32 Features

* **Window Alignment:** Find the loudest `32 ms` block, place a `512`-sample (`64 ms`) Hann-windowed radix-2 FFT (`15.625 Hz/bin`) starting `8 ms` before that block, and run a second `512`-sample FFT `64 ms` later.

* **Indices `0-15`:** 16 log-spaced band energies from the impact window ($47\text{-}4000\text{ Hz}$, with narrower bands below $550\text{ Hz}$).

* **Indices `16-23`:** 8 coarser log band energies from the `+64 ms` decay window.

* **Indices `24-28`:** $\log(\text{peak 32ms RMS})$, $\log(\text{clip RMS})$, crest factor, peak-to-mean RMS ratio, and `+64 ms` decay ratio.

* **Indices `29-31`:** Zero-crossing rate, normalized spectral centroid, and log low-to-high energy ratio (`log(E_low / E_high)`, comparing $47\text{-}359\text{ Hz}$ vs. $1000\text{-}4000\text{ Hz}$).

### Symmetric INT8 MLP (`32-16-4`)

Weights and activations use symmetric signed `INT8` quantization ($Z = 0$) to save flash memory and run integer math on the Cortex-M33:

$$
s = \frac{\max(\vert{}X\vert{})}{127}, \qquad X_q = \text{clip}\left(\text{round}\left(\frac{X}{s}\right), -127, 127\right)
$$

* **Biases:** Stored as `int32_t` scaled by `s_in * s_w1` for Layer 1 and `s_h1 * s_w2` for Layer 2.

* **Fixed-Point Requantization ($Q20$):** After Layer 1 `INT8` $\times$ `INT8` $\rightarrow$ `INT32` accumulation and ReLU, hidden outputs are scaled back to `INT8` using integer shift arithmetic instead of floating-point division:

$$
h_{1,q} = \text{clip}\left(\left(\text{acc}_1 \cdot M_{Q20} + 2^{19}\right) \gg 20,\; 0,\; 127\right), \quad M_{Q20} = \text{round}\left(\frac{s_{\text{in}} \cdot s_{w1}}{s_{h1}} \cdot 2^{20}\right)
$$

* **Memory Size:** Quantization shrinks parameter storage from `2,384 bytes` (FP32) to `656 bytes` (INT8), a `3.6x` reduction. A golden test vector is exported in `model_weights.h` to verify C output against Python on boot.

* **Alarm Rule:** Layer 2 dequantized logits pass through softmax. The buzzer on `GP15` only fires when $\arg\max(\text{logits}) == 0$ and $P(\text{fall impact}) \ge 0.80$.
