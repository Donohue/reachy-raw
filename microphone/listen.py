"""Live microphone meter for Reachy Mini: loudness per channel, plus the direction
the sound is coming from. No SDK: arecord for the audio, pyusb for the direction.

    python listen.py                 # meter only
    python listen.py --save out.wav  # meter, and keep everything it heard

The mic is a USB card ("Reachy Mini Audio", an XMOS XVF3800 like Seeed's ReSpeaker).
It gives 16 kHz stereo 16-bit, already beamformed and echo-cancelled by the chip.
The chip also estimates the direction of arrival (DoA), read over USB control
transfers, separate from the audio stream.

Run on the robot (no sudo needed). If the daemon is running, this borrows the
microphone from it and gives it back on exit:
    /venvs/apps_venv/bin/python listen.py
"""

import argparse
import math
import struct
import subprocess
import sys
import urllib.request
import wave

import numpy as np
import usb.core

RATE, CHANNELS = 16000, 2
BLOCK = RATE // 10  # 100 ms per meter update
DAEMON = "http://localhost:8000/api/media"

# ---------------------------------------------------------------------------
# Direction of arrival, read from the XVF3800 (Pollen's audio_control_utils.py)
#
# A read is a vendor control transfer: wValue = 0x80 | command, wIndex = resource.
# The reply is one status byte, then the values. DOA_VALUE_RADIANS is
# resource 20, command 19: two floats, (angle, speech detected).
# ---------------------------------------------------------------------------
USB_IDS = [(0x38FB, 0x1001), (0x2886, 0x001A)]  # Reachy Mini Audio, older ReSpeaker firmware
DOA_RESID, DOA_CMDID = 20, 19
STATUS_OK, STATUS_RETRY = 0, 64


def open_mic_usb():
    try:  # the robot's venv ships libusb as a package; fall back to the system one
        from libusb_package import get_libusb1_backend

        backend = get_libusb1_backend()
    except ImportError:
        backend = None
    for vid, pid in USB_IDS:
        dev = usb.core.find(idVendor=vid, idProduct=pid, backend=backend)
        if dev is not None:
            return dev
    return None


def read_doa(dev):
    """(angle_radians, speech) or None. 0 rad = robot's left, pi/2 = front, pi = right."""
    for _ in range(100):
        r = dev.ctrl_transfer(0xC0, 0, 0x80 | DOA_CMDID, DOA_RESID, 9, 1000)  # IN | vendor | device
        if r[0] == STATUS_OK:
            angle, speech = struct.unpack("<2f", bytes(r[1:9]))
            return angle, speech > 0.5
        if r[0] != STATUS_RETRY:
            return None
    return None


# ---------------------------------------------------------------------------


def daemon_call(action):
    """POST release/acquire to the daemon. Returns False if it isn't running."""
    try:
        urllib.request.urlopen(urllib.request.Request(f"{DAEMON}/{action}", method="POST"), timeout=5)
        return True
    except OSError:
        return False


def bar(db, width=30):
    filled = int(width * max(0.0, min(1.0, (db + 60) / 60)))  # -60..0 dBFS
    return "#" * filled + "." * (width - filled)


def direction(angle):
    deg = math.degrees(angle)
    side = "left " if deg < 75 else "right" if deg > 105 else "front"
    return f"{deg:5.0f} deg {side}"


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--save", metavar="WAV", help="also write the audio to this .wav")
    args = ap.parse_args()

    borrowed = daemon_call("release")
    if borrowed:
        print("Daemon is running, borrowing the microphone")
    dev = open_mic_usb()
    if dev is None:
        print("(no USB control access to the mic: direction will be blank)")

    rec = subprocess.Popen(
        ["arecord", "-q", "-D", "hw:0,0", "-f", "S16_LE", "-r", str(RATE), "-c", str(CHANNELS), "-t", "raw"],
        stdout=subprocess.PIPE,
    )
    out = None
    if args.save:
        out = wave.open(args.save, "wb")
        out.setnchannels(CHANNELS)
        out.setsampwidth(2)
        out.setframerate(RATE)

    print("Listening, Ctrl-C to stop\n")
    try:
        while True:
            data = rec.stdout.read(BLOCK * CHANNELS * 2)
            if len(data) < BLOCK * CHANNELS * 2:
                raise SystemExit("arecord stopped (is something else using the mic?)")
            if out:
                out.writeframes(data)
            samples = np.frombuffer(data, dtype="<i2").reshape(-1, CHANNELS) / 32768.0
            rms = np.sqrt(np.mean(samples**2, axis=0))
            db = 20 * np.log10(np.maximum(rms, 1e-6))

            doa = read_doa(dev) if dev is not None else None
            where = f"{direction(doa[0])}  {'speech' if doa[1] else '      '}" if doa else ""
            sys.stdout.write(f"\rL {bar(db[0])} {db[0]:6.1f}  R {bar(db[1])} {db[1]:6.1f} dBFS   {where}  ")
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        print()
        rec.terminate()
        rec.wait()
        if out:
            out.close()
            print(f"Saved {args.save}")
        if borrowed:
            print("Giving the microphone back to the daemon")
            daemon_call("acquire")


if __name__ == "__main__":
    main()
