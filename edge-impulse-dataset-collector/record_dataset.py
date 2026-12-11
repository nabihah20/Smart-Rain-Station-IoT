"""
Edge Impulse Audio Dataset Collector, Quality Checker & WAV Playback Tool
Target: ESP32-S3 AMOLED (ES7210 16kHz 16-bit Mono PCM)
Saves 1.0-second WAV files directly into Edge Impulse formatted folders:
  - dataset/tip/
  - dataset/knock/
  - dataset/background/

Features:
  - Built-in Windows speaker playback (winsound) so you can HEAR every clip immediately
  - Instant audio quality meter (Peak, RMS, Silent/Clipping warning)
  - Keep / Replay / Discard review right after recording
  - Browse & listen back to any saved recording in the dataset
"""

import os
import sys
import time
import wave
import math
import struct
import serial

try:
    import winsound
    HAS_WINSOUND = True
except ImportError:
    HAS_WINSOUND = False

SAMPLE_RATE = 16000
BYTES_PER_SAMPLE = 2  # 16-bit mono
CLIP_DURATION_SEC = 1.0  # 1-second audio clips for Edge Impulse
CLIP_BYTES = int(SAMPLE_RATE * BYTES_PER_SAMPLE * CLIP_DURATION_SEC)  # 32,000 bytes

DATASET_ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dataset")
CLASSES = ["tip", "knock", "background"]

for c in CLASSES:
    os.makedirs(os.path.join(DATASET_ROOT, c), exist_ok=True)


def list_existing_counts():
    counts = {}
    for c in CLASSES:
        path = os.path.join(DATASET_ROOT, c)
        files = [f for f in os.listdir(path) if f.endswith(".wav")]
        counts[c] = len(files)
    return counts


def analyze_pcm(pcm_bytes):
    num_samples = len(pcm_bytes) // 2
    if num_samples == 0:
        return 0, 0.0, 0.0, "EMPTY"
    samples = struct.unpack(f"<{num_samples}h", pcm_bytes[:num_samples * 2])
    peak = max(abs(s) for s in samples)
    rms = math.sqrt(sum(s * s for s in samples) / num_samples)
    nz_pct = (sum(1 for s in samples if s != 0) * 100.0) / num_samples

    if peak == 0:
        status = "ERROR: COMPLETELY SILENT (ALL ZEROS)! Re-flash ESP32 firmware!"
    elif nz_pct < 85.0:
        status = f"WARNING: CHOPPED/DROPPED AUDIO ({nz_pct:.1f}% dense)! Re-flash FW_V3!"
    elif peak < 150:
        status = "VERY QUIET (Ambient silence / faint sound)"
    elif peak >= 32500:
        status = "LOUD / CLIPPING (Peak hit max 32767)"
    else:
        status = f"GOOD AUDIO SIGNAL ({nz_pct:.1f}% dense)"
    return peak, rms, nz_pct, status


def analyze_wav_file(filepath):
    with wave.open(filepath, "rb") as wf:
        frames = wf.readframes(wf.getnframes())
    return analyze_pcm(frames)


def play_wav(filepath):
    if not os.path.exists(filepath):
        print(f"  [ERROR] File not found: {filepath}")
        return
    if not HAS_WINSOUND:
        print(f"  [INFO] Playback requires Windows winsound. Open file directly: {filepath}")
        return
    print(f"  [PLAYING] {os.path.basename(filepath)} ...")
    try:
        winsound.PlaySound(filepath, winsound.SND_FILENAME)
    except Exception as e:
        print(f"  [ERROR] Playback failed: {e}")


def delete_all_dataset():
    removed = 0
    for c in CLASSES:
        path = os.path.join(DATASET_ROOT, c)
        for f in os.listdir(path):
            if f.endswith(".wav"):
                try:
                    os.remove(os.path.join(path, f))
                    removed += 1
                except Exception as e:
                    print(f"Error removing {f}: {e}")
    print(f"[SUCCESS] Cleared {removed} recorded samples from dataset folders.")


def save_wav(filepath, pcm_bytes):
    with wave.open(filepath, "wb") as wf:
        wf.setnchannels(1)                 # Mono
        wf.setsampwidth(BYTES_PER_SAMPLE)  # 16-bit (2 bytes)
        wf.setframerate(SAMPLE_RATE)       # 16 kHz
        wf.writeframes(pcm_bytes)


def review_existing_samples():
    print("\n--- PLAYBACK & INSPECT SAVED SAMPLES ---")
    for idx, c in enumerate(CLASSES, 1):
        path = os.path.join(DATASET_ROOT, c)
        files = sorted([f for f in os.listdir(path) if f.endswith(".wav")])
        print(f"  [{idx}] {c.upper()} ({len(files)} files)")
    cat_choice = input("Select category [1=tip / 2=knock / 3=background / Enter=cancel]: ").strip()
    if cat_choice not in ("1", "2", "3"):
        return

    c = CLASSES[int(cat_choice) - 1]
    path = os.path.join(DATASET_ROOT, c)
    files = sorted([f for f in os.listdir(path) if f.endswith(".wav")])
    if not files:
        print(f"  No .wav files found in {c}.")
        return

    print(f"\nSaved files in [{c.upper()}]:")
    for i, f in enumerate(files, 1):
        fp = os.path.join(path, f)
        peak, rms, nz_pct, status = analyze_wav_file(fp)
        print(f"  [{i:2d}] {f} | Peak: {peak:5d} | RMS: {rms:6.1f} | Dense: {nz_pct:5.1f}% | {status}")

    print("\nOptions: enter file number (e.g. 1) to PLAY, 'a' to play ALL, 'd <num>' to DELETE, or Enter to go back.")
    while True:
        cmd = input("Playback command: ").strip().lower()
        if not cmd:
            break
        elif cmd == "a":
            for f in files:
                play_wav(os.path.join(path, f))
                time.sleep(0.3)
        elif cmd.startswith("d "):
            try:
                num = int(cmd.split()[1])
                if 1 <= num <= len(files):
                    target = os.path.join(path, files[num - 1])
                    os.remove(target)
                    print(f"  [DELETED] {files[num - 1]}")
                    files.pop(num - 1)
                else:
                    print("  Invalid file number.")
            except ValueError:
                print("  Usage: d <number>")
        else:
            try:
                num = int(cmd)
                if 1 <= num <= len(files):
                    play_wav(os.path.join(path, files[num - 1]))
                else:
                    print("  Invalid file number.")
            except ValueError:
                print("  Enter a file number, 'a', 'd <num>', or press Enter to return.")


def record_clip(ser, class_name, auto_play=True):
    # Flush any lingering bytes
    ser.reset_input_buffer()

    # Start stream command
    ser.write(b"S")
    time.sleep(0.05)

    # Wait for ESP32 sync token (with timeout guard)
    start_wait = time.time()
    line = ""
    while "[ESP32_STREAM_START]" not in line:
        line = ser.readline().decode("utf-8", errors="ignore")
        if time.time() - start_wait > 3.0:
            print("  [ERROR] Timed out waiting for [ESP32_STREAM_START] from ESP32.")
            ser.write(b"X")
            return None

    print(f"  -> Recording 1.0s clip for [{class_name.upper()}]... (Action now!)")

    # Read exactly 1 second of audio
    captured = bytearray()
    read_start = time.time()
    while len(captured) < CLIP_BYTES:
        chunk = ser.read(min(CLIP_BYTES - len(captured), 4096))
        if chunk:
            captured.extend(chunk)
        elif time.time() - read_start > 4.0:
            print(f"  [ERROR] Stream timed out after {len(captured)}/{CLIP_BYTES} bytes.")
            ser.write(b"X")
            return None

    # Stop stream command
    ser.write(b"X")
    time.sleep(0.05)
    ser.reset_input_buffer()

    # Analyze audio quality immediately
    peak, rms, nz_pct, status = analyze_pcm(captured)

    # Generate filename and save temporarily so winsound can play it
    timestamp = int(time.time() * 1000)
    filename = f"{class_name}_{timestamp}.wav"
    filepath = os.path.join(DATASET_ROOT, class_name, filename)
    save_wav(filepath, captured)

    print(f"  [CAPTURED] {filename}")
    print(f"  [QUALITY ] Peak: {peak:5d} / 32767 | RMS: {rms:6.1f} | Dense: {nz_pct:5.1f}% | {status}")

    if auto_play and HAS_WINSOUND:
        play_wav(filepath)

    # Interactive review so user can verify if the sound is clean
    while True:
        ans = input("  -> Keep this clip? [Enter/y = KEEP | p = REPLAY | d = DISCARD]: ").strip().lower()
        if ans in ("", "y", "k"):
            print(f"  [SAVED] Kept {filename}")
            return filepath
        elif ans == "p":
            play_wav(filepath)
        elif ans in ("d", "n"):
            if os.path.exists(filepath):
                os.remove(filepath)
            print(f"  [DISCARDED] Deleted {filename}")
            return None
        else:
            print("  Please press Enter (keep), 'p' (replay), or 'd' (discard).")


def main():
    # Allow offline playback mode: python record_dataset.py --play
    if "--play" in sys.argv:
        review_existing_samples()
        return

    port = "COM8"
    baud = 921600
    auto_play = True
    last_saved_file = None

    print("==================================================================")
    print("   EDGE IMPULSE AUDIO DATASET COLLECTOR - ESP32-S3 AMOLED        ")
    print("   Sample Rate: 16,000 Hz | 16-bit Mono | Format: .WAV           ")
    print("   Auto-Playback After Recording: ON (Windows Speaker)           ")
    print("==================================================================")

    counts = list_existing_counts()
    print("Current Dataset Counts:")
    for c, cnt in counts.items():
        print(f"  - {c.ljust(12)}: {cnt} samples")
    print("==================================================================")
    print("Connecting to ESP32 on", port, "at", baud, "baud...")

    try:
        ser = serial.Serial(port, baud, timeout=1.0)
        time.sleep(1.0)
        ser.write(b"X")
        time.sleep(0.1)
        ser.reset_input_buffer()
    except Exception as e:
        print(f"\n[ERROR] Could not open port {port}: {e}")
        print("Please check that the Arduino Serial Monitor is closed and board is plugged in.")
        print("TIP: You can still listen to saved recordings offline with: python record_dataset.py --play")
        sys.exit(1)

    print("[CONNECTED] ESP32 Ready! Checking firmware & microphone status...")
    ser.reset_input_buffer()
    ser.write(b"V")
    time.sleep(0.2)
    diag_resp = ser.read(ser.in_waiting or 256).decode("utf-8", errors="ignore").strip()
    if "[FW_V3]" in diag_resp:
        for ln in diag_resp.splitlines():
            if "[FW_V3]" in ln:
                print(f"  [DIAG] {ln.strip()}")
    elif "[FW_V2]" in diag_resp:
        print("  [WARNING] ESP32 is running older [FW_V2] (had I2S 11%-density frame dropout bug).")
        print("  -> Please re-flash FW_V3 (edge-impulse-dataset-collector.ino) before recording!")
    else:
        print("  [WARNING] ESP32 did NOT respond with [FW_V3]!")
        print("  -> Close & reopen edge-impulse-dataset-collector.ino in Arduino IDE and re-upload!\n")
    print()

    try:
        while True:
            counts = list_existing_counts()
            print("------------------------------------------------------------------")
            print("Choose action:")
            print(f"  [1] TIP BUCKET   (Current: {counts['tip']:2d} samples) - Tip left or right bucket")
            print(f"  [2] STEEL KNOCK  (Current: {counts['knock']:2d} samples) - Tap or knock the steel frame")
            print(f"  [3] BACKGROUND   (Current: {counts['background']:2d} samples) - Room silence, water drops")
            print(f"  [p] PLAYBACK     - Listen & inspect saved .wav recordings")
            print(f"  [a] Toggle Auto-Playback after recording (Currently: {'ON' if auto_play else 'OFF'})")
            print(f"  [u] Undo/Delete last saved sample")
            print(f"  [c] CLEAR ALL recordings and restart from 0")
            print(f"  [q] Quit")
            print("------------------------------------------------------------------")

            choice = input("Enter choice [1/2/3/p/a/u/c/q]: ").strip().lower()

            if choice == "1":
                saved = record_clip(ser, "tip", auto_play=auto_play)
                if saved:
                    last_saved_file = saved
            elif choice == "2":
                saved = record_clip(ser, "knock", auto_play=auto_play)
                if saved:
                    last_saved_file = saved
            elif choice == "3":
                saved = record_clip(ser, "background", auto_play=auto_play)
                if saved:
                    last_saved_file = saved
            elif choice == "p":
                review_existing_samples()
            elif choice == "a":
                auto_play = not auto_play
                print(f"  [CONFIG] Auto-Playback is now {'ON' if auto_play else 'OFF'}")
            elif choice == "u":
                if last_saved_file and os.path.exists(last_saved_file):
                    os.remove(last_saved_file)
                    print(f"  [REMOVED] Deleted last saved sample: {os.path.basename(last_saved_file)}")
                    last_saved_file = None
                else:
                    print("  No recent sample to undo (use [p] -> 'd <num>' to delete any specific file).")
            elif choice == "c":
                confirm = input("Are you sure you want to delete ALL samples and restart? (y/n): ").strip().lower()
                if confirm == "y":
                    delete_all_dataset()
                    last_saved_file = None
            elif choice == "q":
                print("Exiting collector tool. Goodbye!")
                break
            else:
                print("Invalid input. Please enter 1, 2, 3, p, a, u, c, or q.")
            print()

    finally:
        try:
            ser.write(b"X")
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
