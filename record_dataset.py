import os
import struct
import sys
import time
import wave

import serial
import serial.tools.list_ports

SAMPLE_RATE = 8000
CLIP_SAMPLES = 8000
PACKET_BYTES = 4 + 6 + (CLIP_SAMPLES * 2) + 4  # "AUD1" + 3x uint16 + 8000x uint16 + "END1"

CLASSES = {
    "1": ("fall_impact", "T"),   # Pre-triggered on Pico (walk away & drop weighted bag)
    "2": ("sharp_nonfall", "T"), # Pre-triggered on Pico (claps, keys, doors, dropped book/cup)
    "3": ("speech_tv", "C"),     # Immediate 1s capture (talking, laughing, loud TV/video)
    "4": ("ambient_quiet", "C"), # Immediate 1s capture (quiet room, fan/HVAC, footsteps)
}


def find_pico_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        desc = f"{p.device} {p.description} {p.manufacturer}".lower()
        if any(k in desc for k in ("pico", "rp2", "usbmodem", "usb serial", "ttyacm")):
            return p.device
    if ports:
        print("Available serial ports:")
        for idx, p in enumerate(ports):
            print(f"[{idx}] {p.device} - {p.description}")
        choice = input("Select port index: ").strip()
        return ports[int(choice)].device
    sys.exit("No USB serial ports detected. Check USB cable and close VS Code Serial Monitor.")


def read_exact(ser, n_bytes, timeout_s=60.0):
    buf = bytearray()
    deadline = time.time() + timeout_s
    while len(buf) < n_bytes:
        if time.time() > deadline:
            return None
        chunk = ser.read(n_bytes - len(buf))
        if chunk:
            buf.extend(chunk)
    return bytes(buf)


def next_filename(folder, label):
    os.makedirs(folder, exist_ok=True)
    existing = [f for f in os.listdir(folder) if f.endswith(".wav")]
    return os.path.join(folder, f"{label}_{len(existing) + 1:03d}.wav")


def save_wav(filepath, raw_u12, dc_center):
    # Scale centered 12-bit ADC (-2048..+2047) cleanly into signed 16-bit PCM
    pcm16 = [max(-32768, min(32767, int((s - dc_center) * 16))) for s in raw_u12]
    with wave.open(filepath, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(struct.pack(f"<{len(pcm16)}h", *pcm16))


def enter_silent_mode(ser, retries=5):
    ser.dtr = False
    ser.rts = False
    time.sleep(0.15)
    ser.dtr = True
    ser.rts = True
    time.sleep(0.35)
    ser.reset_input_buffer()

    ser.write(b"X")
    ser.flush()
    time.sleep(0.1)
    ser.reset_input_buffer()
    
    buf = bytearray()
    for _ in range(retries):
        ser.write(b"S")
        deadline = time.time() + 0.8
        while time.time() < deadline:
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                buf.extend(chunk)
                if b"OK_S" in buf:
                    time.sleep(0.1)
                    ser.reset_input_buffer()
                    return True, bytes(buf)
    return False, bytes(buf)

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_pico_port()
    print(f"Connecting to Pico 2W on {port}...")

    ser = serial.Serial(port, baudrate=115200, timeout=0.2)
    ok, raw = enter_silent_mode(ser)
    
    if ok:
        print("Pico 2W locked into silent dataset-recording mode (piezo muted).")
    else:
        print("Handshake failed. Bytes received:", repr(raw[:80]))
        if b"DC:" in raw:
            print("-> Pico is still streaming Phase 1 telemetry")
        elif not raw:
            print("-> Zero bytes received. Confirm USB Port and close Serial Monitor")

    # ser.write(b"S")
    # ack = read_exact(ser, 4, timeout_s=3.0)
    # if ack != b"OK_S":
    #     ser.reset_input_buffer()
    #     print("Note: Did not see OK_S handshake (make sure updated Phase 2 main.c is flashed).")
    # else:
    #     print("Pico 2W locked into silent dataset-recording mode (piezo muted).")

    try:
        while True:
            counts = {
                lbl: (
                    len([f for f in os.listdir(os.path.join("dataset", lbl)) if f.endswith(".wav")])
                    if os.path.isdir(os.path.join("dataset", lbl))
                    else 0
                )
                for lbl, _ in CLASSES.values()
            }
            print("\n----------------------------------------------------")
            print(
                f"Dataset counts -> [1] fall_impact: {counts['fall_impact']} | "
                f"[2] sharp_nonfall: {counts['sharp_nonfall']} | "
                f"[3] speech_tv: {counts['speech_tv']} | "
                f"[4] ambient_quiet: {counts['ambient_quiet']}"
            )
            cmd = input("Pick class [1-4], [b] recalibrate room, or [q] quit: ").strip().lower()

            if cmd == "q":
                break
            if cmd == "b":
                print("Stay quiet for 2 seconds while Pico recalibrates...")
                ser.reset_input_buffer()
                ser.write(b"B")
                if read_exact(ser, 4, timeout_s=5.0) == b"OK_B":
                    print("Baseline updated.")
                continue
            if cmd not in CLASSES:
                continue

            label, mode = CLASSES[cmd]
            ser.reset_input_buffer()

            if mode == "T":
                print(f"[ARMED for '{label}'] Walk away and trigger sound within 45s...")
                ser.write(b"T")
                pkt = read_exact(ser, PACKET_BYTES, timeout_s=45.0)
                if pkt is None:
                    ser.write(b"X")
                    read_exact(ser, 4, timeout_s=2.0)
                    print("Timed out waiting for trigger. Cancelled.")
                    continue
            else:
                print(f"[RECORDING '{label}'] Capturing 1.0s right now...")
                ser.write(b"C")
                pkt = read_exact(ser, PACKET_BYTES, timeout_s=5.0)
                if pkt is None:
                    print("Capture timed out.")
                    continue

            if pkt[:4] != b"AUD1" or pkt[-4:] != b"END1":
                print("Packet framing mismatch-flushing buffer, try again.")
                ser.reset_input_buffer()
                continue

            c_min, c_max, dc_int = struct.unpack("<3H", pkt[4:10])
            samples = struct.unpack(f"<{CLIP_SAMPLES}H", pkt[10 : 10 + CLIP_SAMPLES * 2])
            p2p = c_max - c_min

            clip_warn = (
                " [WARNING: RAIL CLIPPING - drop slightly softer/farther]"
                if p2p >= 4005
                else ""
            )
            out_path = next_filename(os.path.join("dataset", label), label)
            save_wav(out_path, samples, dc_int)
            print(f"Saved {out_path} | DC={dc_int} | Min={c_min} Max={c_max} P2P={p2p}{clip_warn}")
    finally:
        ser.write(b"V")
        ser.close()
        print("Restored Pico 2W standalone demo mode and closed port.")


if __name__ == "__main__":
    main()
