"""Print Reachy Mini motor positions once per second, straight off /dev/ttyAMA3.

Run on the robot with the daemon stopped:
    sudo systemctl stop reachy-mini-daemon
    sudo /venvs/apps_venv/bin/python print_positions.py
    sudo systemctl start reachy-mini-daemon
"""

import struct
import time

import serial  # pyserial, already in the robot's apps venv

MOTORS = {10: "body", 11: "s1", 12: "s2", 13: "s3", 14: "s4", 15: "s5", 16: "s6",
          17: "ant_r", 18: "ant_l"}


def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) if crc & 0x8000 else (crc << 1)
        crc &= 0xFFFF
    return crc


def read_position(port, motor_id):
    # Dynamixel 2.0 READ: header, id, length=7, instruction 0x02, address 132, 4 bytes
    pkt = b"\xff\xff\xfd\x00" + struct.pack("<BHBHH", motor_id, 7, 0x02, 132, 4)
    pkt += struct.pack("<H", crc16(pkt))
    port.reset_input_buffer()
    port.write(pkt)
    reply = port.read(len(pkt) + 15)  # may include an echo of what we sent
    # Reply: ff ff fd 00 | id | len(2) | 0x55 | error | 4 data bytes | crc(2)
    i = reply.find(b"\xff\xff\xfd\x00" + bytes([motor_id]) + b"\x08\x00\x55")
    if i == -1 or len(reply) < i + 15:
        return None
    raw = struct.unpack_from("<i", reply, i + 9)[0]
    return (raw - 2048) * 360 / 4096  # degrees from centre


with serial.Serial("/dev/ttyAMA3", 1_000_000, timeout=0.02) as port:
    while True:
        parts = []
        for mid, name in MOTORS.items():
            deg = read_position(port, mid)
            parts.append(f"{name}={deg:7.1f}" if deg is not None else f"{name}=    ---")
        print("  ".join(parts), flush=True)
        time.sleep(1)
