# Offline Acoustic Fall Detector (Raspberry Pi Pico 2W / RP2350)

An offline acoustic fall detector built on a **Raspberry Pi Pico 2W (RP2350)**. The system listens for heavy, low-frequency floor impacts (`fall_impact`) while ignoring common room sounds like speech, TV audio, claps, dropped keys, and door slams. All audio processing runs locally on the microcontroller without cameras, wearables, or a network connection.

---

## How It Works

The firmware uses a two-stage pipeline to keep power use low and reduce false alarms:

1. **Stage 1: Hardware Energy Gate (DMA + RMS)**
   The ADC samples 12-bit audio at `8,000 Hz` using DMA in `32 ms` (`256`-sample) blocks. On startup, the board measures the `1.65 V` DC midpoint and quiet room noise floor to set a loudness threshold.
2. **Stage 2: INT8 MLP Classifier (Phase 2/3)**
   When a sound crosses Stage 1, the firmware saves a `1.0 s` (`8,000`-sample) window that includes `224 ms` of audio from before the spike. It extracts 32 frequency and time-domain features and runs a quantized `32-16-4` neural network. The buzzer only turns on if `fall_impact` is the top class with at least `0.80` probability.

---

## Repository Structure

```text
offline-file-detector-main/
├── CMakeLists.txt           # Pico SDK build configuration
├── pico_sdk_import.cmake    # Raspberry Pi Pico SDK CMake helper
├── main2.c                  # Phase 2 firmware: DMA circular buffer and binary USB streamer
├── record_dataset.py        # Python CLI for recording labeled 1.0 s WAV clips
├── archive/
│   └── main.c               # Phase 1 standalone hardware and telemetry firmware
└── .gitignore               # Ignores build/ outputs, .venv/, and dataset/ WAV files
```

Note: `train_and_quantize.py`, `dataset/`, and the generated `model_weights.h` are created locally during training and Phase 3 deployment.

---

## Hardware Connections

| Component | Pin / Terminal | Pico 2W Pin | Role |
| :--- | :--- | :--- | :--- |
| **MAX4466 Mic Amp** | `OUT` | `GP26` (`ADC0`) | Analog audio input (`1.65 V` DC bias) |
| **MAX4466 Mic Amp** | `VCC` / `GND` | `3V3(OUT)` / `GND` | Power supply (mic capsule overhanging breadboard edge) |
| **Decoupling Caps** | `0.1 uF` + `10 uF` | Across `3V3(OUT)` and `GND` | Filters switching noise from the 3.3 V regulator |
| **Active Piezo Buzzer** | `+` / `-` | `GP15` / `GND` | Startup chirp and fall alarm |
| **Onboard `BOOTSEL`** | Built-in button | QSPI CS (polled in C) | Runtime mute and room-baseline recalibration |

---

## Setup and Usage

### 1. Build and Flash Firmware (VS Code + Pico SDK)
1. Open the repository folder in VS Code with the **Raspberry Pi Pico** extension installed.
2. Confirm `CMakeLists.txt` lists `main2.c` inside `add_executable(...)`.
3. Click **Compile** in the status bar to build the `.uf2` file inside `build/`.
4. Hold **`BOOTSEL`** while plugging in the Pico 2W, then copy the `.uf2` file onto the `RP2350` drive.
5. Wait about 5 seconds for the startup double-chirp and 2-second quiet room calibration to finish.

### 2. Set Up Python
Create a local virtual environment and install `pyserial` (along with `numpy` and `scikit-learn` for training):

```powershell
python -m venv .venv
.\.venv\Scripts\pip.exe install pyserial numpy scikit-learn
```

### 3. Record the Dataset (`record_dataset.py`)
1. Close VS Code **Serial Monitor** (**Stop Monitoring**) so the COM port is free.
2. Run the recorder with your Pico's serial port (for example, `COM3` on Windows or `/dev/cu.usbmodem...` on macOS):
   ```powershell
   .\.venv\Scripts\python.exe record_dataset.py COM3
   ```
3. Record 60 clips per class (240 total) using the menu:
   * **`[1] fall_impact`** (Triggered Mode `'T'`): Heavy, muffled floor drops (such as a towel-wrapped `10-15 lb` weighted backpack dropped on bare floor or carpet at `1.5-3.5 m`).
   * **`[2] sharp_nonfall`** (Triggered Mode `'T'`): Loud non-fall sounds like hand claps, hardcover book drops, metal keys, door slams, and desk knocks.
   * **`[3] speech_tv`** (Immediate Mode `'C'`): Normal talking, laughs, shouts, and loud phone or speaker dialogue.
   * **`[4] ambient_quiet`** (Immediate Mode `'C'`): Quiet room air, fan or HVAC hum, walking footsteps, and chair noise.
   * **`[b]`**: Re-run the 2-second quiet room baseline calibration.
   * **`[q]`**: Exit silent recorder mode and return to standalone telemetry.

---

## Project Status

- [x] **Phase 1 (Hardware and Telemetry):** Breadboard build, `1.65 V` DC midpoint calibration, `32 ms` DMA RMS energy gate, piezo alerts, and `BOOTSEL` button control.
- [x] **Phase 2 (Data Pipeline and Quantization):** `224 ms` pre-roll circular buffer, unbuffered binary USB protocol (`AUD1`...`END1`), Windows DTR handshake, 240-clip WAV dataset collection, and 32-feature INT8 MLP training script.
- [ ] **Phase 3 (On-Device C Deployment):** Pure-C 512-point radix-2 FFT, 32-feature extraction, symmetric INT8 MLP inference (`model_weights.h`), confidence-gated fall alarm, and FP32 vs. INT8 latency testing on RP2350.
