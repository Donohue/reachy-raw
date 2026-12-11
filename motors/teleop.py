"""Drive Reachy Mini from the keyboard, talking straight to the motors on /dev/ttyAMA3.
No SDK, no daemon: just pyserial, numpy, and the head's inverse kinematics.

    left / right   rotate body
    w / s          head up / down        (z)
    a / d          head left / right     (y)
    r / f          head forward / back   (x)
    z / x          left antenna
    , / .          right antenna
    space          recentre everything
    q              quit (motors keep holding their pose)

Run on the robot with the daemon stopped:
    sudo systemctl stop reachy-mini-daemon
    sudo /venvs/apps_venv/bin/python teleop_raw.py
    sudo systemctl start reachy-mini-daemon
"""

import curses
import math
import struct
import time

import numpy as np
import serial

PORT = "/dev/ttyAMA3"
BODY_ID = 10
HEAD_IDS = [11, 12, 13, 14, 15, 16]  # stewart_1..6
ANT_R_ID, ANT_L_ID = 17, 18
# Raw position limits per head motor (from Pollen's hardware_config.yaml)
HEAD_RAW_LIMITS = [(1502, 2958), (1138, 2844), (1502, 2958), (1138, 2594), (1252, 2958), (1138, 2594)]

STEP_MM = 2.0
STEP_BODY_DEG = 5.0
LIMIT_MM = {"x": (-15, 15), "y": (-20, 20), "z": (-20, 15)}  # cautious; IK reaches further
LIMIT_BODY_DEG = 160.0
STEP_ANT_DEG = 10.0
LIMIT_ANT_DEG = 175.0  # antennas turn both ways; the sleep pose folds them to +/-175
# Pollen's neutral pose tilts the antennas 10 deg apart "to reduce shaking at vertical"
HOME = {"x": 0.0, "y": 0.0, "z": 0.0, "body": 0.0, "ant_r": -10.0, "ant_l": 10.0}

# ---------------------------------------------------------------------------
# Head geometry (from reachy_mini/assets/kinematics_data.json)
#
# The head is a Stewart platform: 6 motors, each with a 40 mm arm, each arm
# joined to the head by an 85 mm rod. Given where you want the head, each
# rod's attachment point is known, and each motor angle has a closed-form
# solution (Pollen's Rust kinematics, ported to numpy below).
# ---------------------------------------------------------------------------
ARM = 0.04  # motor arm length (m)
ROD = 0.085  # rod length (m)
HEAD_Z_OFFSET = 0.177  # "head pose" origin sits this far above the IK frame

BRANCHES = [  # (solution, attachment point on head, T_motor_world) for stewart_1..6
    (0, [0.020648178337, 0.021763723639, 1.03457e-07],
     [[0.86602479158, -0.500001060363, -2.298079e-06, -0.00999984808], [4.490196e-06, 3.181077e-06, 0.999999999985, -0.076633460372], [-0.500001060348, -0.866024791577, 4.999994e-06, 0.036660157579], [0.0, 0.0, 0.0, 1.0]]),
    (1, [0.008523815718, 0.028763668526, 1.18344e-07],
     [[-0.866021118344, 0.500007422522, 2.29807e-06, -0.010000552276], [-4.49022e-06, -3.181063e-06, -0.999999999985, 0.076633460372], [-0.500007422508, -0.866021118341, 5.000011e-06, 0.036660087126], [0.0, 0.0, 0.0, 1.0]]),
    (0, [-0.029172011377, 0.00699994294, 4.029e-08],
     [[6.326795e-06, 0.99999999998, -7e-12, -0.009999884141], [-1.019615e-06, 1.4e-11, 0.999999999999, -0.076633460374], [0.999999999979, -6.326795e-06, 1.019615e-06, 0.036660683388], [0.0, 0.0, 0.0, 1.0]]),
    (1, [-0.029172040355, -0.00699999601, -3.1608e-08],
     [[-3.673205e-06, -0.999999999993, -0.0, -0.010000000001], [1.019615e-06, -4e-12, -0.999999999999, 0.076633460374], [0.999999999993, -3.673205e-06, 1.019615e-06, 0.036660656852], [0.0, 0.0, 0.0, 1.0]]),
    (0, [0.008523809102, -0.02876371301, -1.43449e-07],
     [[-0.866028464769, -0.499994698176, 2.298079e-06, -0.01000023153], [4.490173e-06, -3.18111e-06, 0.999999999985, -0.076633460372], [-0.499994698161, 0.866028464767, 4.999994e-06, 0.036660160595], [0.0, 0.0, 0.0, 1.0]]),
    (1, [0.020648186723, -0.021763696062, -8.9579e-08],
     [[0.86602479158, 0.500001060363, -2.29807e-06, -0.009999527332], [-4.490196e-06, 3.181096e-06, -0.999999999985, 0.076633460373], [-0.500001060348, 0.866024791577, 5.000011e-06, 0.036660231043], [0.0, 0.0, 0.0, 1.0]]),
]
BRANCHES = [(1.0 if s else -1.0, np.array(b), np.array(T)) for s, b, T in BRANCHES]


def head_ik(x, y, z):
    """Motor angles (radians) for stewart_1..6 to put the head at (x, y, z) metres,
    level and facing forward. Returns None if the pose is out of reach."""
    pose = np.eye(4)
    pose[:3, 3] = [x, y, z + HEAD_Z_OFFSET]
    angles = []
    for sol, attach, t_motor_world in BRANCHES:
        p = t_motor_world @ pose @ np.append(attach, 1.0)  # attachment point in motor frame
        px, py, pz = p[:3]
        r2 = px * px + py * py + pz * pz
        a = r2 + 2 * px * ARM + ARM**2 - ROD**2
        disc = -(r2 - ROD**2 + ARM**2) ** 2 + 4 * ARM**2 * (px * px + py * py)
        if disc < 0:
            return None
        b = 2 * py * ARM + sol * math.sqrt(disc)
        angles.append(math.remainder(2 * math.atan2(b, a), 2 * math.pi))
    return angles


# ---------------------------------------------------------------------------
# Dynamixel Protocol 2.0 over pyserial
# ---------------------------------------------------------------------------
ADDR_OPERATING_MODE = 11
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
MODE_POSITION = 3


def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) if crc & 0x8000 else (crc << 1)
        crc &= 0xFFFF
    return crc


def packet(motor_id, instruction, params):
    body = b"\xff\xff\xfd\x00" + struct.pack("<BHB", motor_id, len(params) + 3, instruction)
    body += params
    return body + struct.pack("<H", crc16(body))


class Bus:
    def __init__(self, port):
        self.s = serial.Serial(port, 1_000_000, timeout=0.02)

    def _ask(self, motor_id, pkt):
        self.s.reset_input_buffer()
        self.s.write(pkt)
        reply = self.s.read(len(pkt) + 32)  # may start with an echo of pkt
        i = reply.find(b"\xff\xff\xfd\x00" + bytes([motor_id]))
        while i != -1:
            if len(reply) >= i + 9 and reply[i + 7] == 0x55:
                length = struct.unpack_from("<H", reply, i + 5)[0]
                return reply[i + 9 : i + 7 + length - 2]
            i = reply.find(b"\xff\xff\xfd\x00" + bytes([motor_id]), i + 1)
        raise IOError(f"motor {motor_id} did not answer")

    def read(self, motor_id, addr, size):
        data = self._ask(motor_id, packet(motor_id, 0x02, struct.pack("<HH", addr, size)))
        return int.from_bytes(data[:size], "little", signed=size == 4)

    def write(self, motor_id, addr, value, size):
        self._ask(motor_id, packet(motor_id, 0x03, struct.pack("<H", addr) + value.to_bytes(size, "little", signed=size == 4)))

    def sync_write_goal(self, goals):
        """goals: {id: radians}. One packet for all motors, no replies."""
        params = struct.pack("<HH", ADDR_GOAL_POSITION, 4)
        for mid, rad in goals.items():
            params += struct.pack("<Bi", mid, rad_to_raw(rad))
        self.s.write(packet(0xFE, 0x83, params))  # 0xFE = broadcast


def rad_to_raw(rad):
    return int(2048 + rad * 4096 / (2 * math.pi))


def raw_to_rad(raw):
    return (raw - 2048) * 2 * math.pi / 4096


# ---------------------------------------------------------------------------


def prepare(bus):
    """Make sure every motor is in position mode with torque on, without a jump."""
    ids = [BODY_ID] + HEAD_IDS + [ANT_R_ID, ANT_L_ID]
    present = {mid: raw_to_rad(bus.read(mid, ADDR_PRESENT_POSITION, 4)) for mid in ids}
    for mid in ids:
        if bus.read(mid, ADDR_OPERATING_MODE, 1) != MODE_POSITION:
            bus.write(mid, ADDR_TORQUE_ENABLE, 0, 1)  # mode can only change with torque off
            bus.write(mid, ADDR_OPERATING_MODE, MODE_POSITION, 1)
    bus.sync_write_goal(present)  # hold where we are...
    for mid in ids:
        bus.write(mid, ADDR_TORQUE_ENABLE, 1, 1)  # ...then switch torque on
    return present


def ease_to(bus, start, goal, seconds=1.5):
    """Smoothly move from start to goal joint angles ({id: rad})."""
    t0 = time.monotonic()
    while (t := (time.monotonic() - t0) / seconds) < 1:
        s = 0.5 - 0.5 * math.cos(math.pi * t)
        bus.sync_write_goal({m: start[m] + s * (goal[m] - start[m]) for m in goal})
        time.sleep(0.02)
    bus.sync_write_goal(goal)


def joint_goals(pos):
    head = head_ik(pos["x"] / 1000, pos["y"] / 1000, pos["z"] / 1000)
    if head is None:
        return None
    if not all(lo <= rad_to_raw(a) <= hi for a, (lo, hi) in zip(head, HEAD_RAW_LIMITS, strict=True)):
        return None
    return {
        BODY_ID: math.radians(pos["body"]),
        **dict(zip(HEAD_IDS, head, strict=True)),
        ANT_R_ID: math.radians(pos["ant_r"]),
        ANT_L_ID: math.radians(pos["ant_l"]),
    }


KEYS = {  # key -> (axis, direction)
    ord("w"): ("z", +1), ord("s"): ("z", -1),
    ord("a"): ("y", +1), ord("d"): ("y", -1),  # +y is the robot's left
    ord("r"): ("x", +1), ord("f"): ("x", -1),
    curses.KEY_LEFT: ("body", +1), curses.KEY_RIGHT: ("body", -1),
    ord("z"): ("ant_l", +1), ord("x"): ("ant_l", -1),
    ord(","): ("ant_r", +1), ord("."): ("ant_r", -1),
}
ANGLE_AXES = {"body": (STEP_BODY_DEG, LIMIT_BODY_DEG), "ant_l": (STEP_ANT_DEG, LIMIT_ANT_DEG),
              "ant_r": (STEP_ANT_DEG, LIMIT_ANT_DEG)}


def main(scr):
    curses.curs_set(0)
    scr.keypad(True)
    bus = Bus(PORT)
    pos = dict(HOME)

    scr.addstr(0, 0, "Taking control of the motors...")
    scr.refresh()
    present = prepare(bus)
    ease_to(bus, present, joint_goals(pos))
    msg = ""

    while True:
        scr.erase()
        scr.addstr(0, 0, __doc__.split("\n\n")[1])
        scr.addstr(11, 0, "head  x={x:+5.1f} mm  y={y:+5.1f} mm  z={z:+5.1f} mm".format(**pos))
        scr.addstr(12, 0, f"body  {pos['body']:+6.1f} deg    antennas  L {pos['ant_l']:+6.1f}  R {pos['ant_r']:+6.1f} deg")
        scr.addstr(14, 0, msg)
        scr.refresh()

        key = scr.getch()
        if key in (ord("q"), 27):
            return
        new = dict(pos)
        if key == ord(" "):
            new = dict(HOME)
        elif key in KEYS:
            axis, sign = KEYS[key]
            if axis in ANGLE_AXES:
                step, lim = ANGLE_AXES[axis]
                new[axis] = max(-lim, min(lim, pos[axis] + sign * step))
            else:
                lo, hi = LIMIT_MM[axis]
                new[axis] = max(lo, min(hi, pos[axis] + sign * STEP_MM))
        else:
            continue

        goals = joint_goals(new)
        if goals is None:
            msg = "out of reach"
            continue
        msg = ""
        if key == ord(" "):
            ease_to(bus, joint_goals(pos), goals, seconds=0.8)
        else:
            bus.sync_write_goal(goals)
        pos = new


def daemon_running():
    import subprocess

    try:
        r = subprocess.run(["systemctl", "is-active", "--quiet", "reachy-mini-daemon"],
                           check=False, stderr=subprocess.DEVNULL)
    except FileNotFoundError:
        return False
    return r.returncode == 0


if __name__ == "__main__":
    if daemon_running():
        raise SystemExit(
            "The Reachy daemon is running and owns /dev/ttyAMA3.\n"
            "Stop it first:  sudo systemctl stop reachy-mini-daemon"
        )
    try:
        curses.wrapper(main)
    except KeyboardInterrupt:
        pass  # Ctrl-C behaves like q: motors keep holding their pose
