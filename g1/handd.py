#!/usr/bin/env python3
"""Background controller for one GMH15 hand. Runs on the G1; started by hands.py start, not by hand.

One process per hand. Commands arrive on a unix socket (run/<side>.sock), one JSON line each way.
This process keeps the pose, whoever sends commands: the hand holds when the Mac or ssh goes away.

The hand has 7 motors for its 11 joints (one per finger, three for the thumb), so poses are motor positions.

States:
    connected  connected, motors off, zero not known (run init after every hand power-up)
    ready      homed, motors on, hand open
    relaxed    homed, motors off: the fingers can be shaped by hand and saved as the grasp
    moving     on the way to a pose
    holding    keeping a pose
    fault      commands keep failing (loose cable). Motors stay on; reconnects every 2 s. If the
               motors are still on it keeps holding, if the hand lost power it needs init again
"""
import argparse
import fcntl
import glob
import json
import math
import os
import select
import signal
import socket
import sys
import time

HERE = os.path.dirname(os.path.realpath(__file__))
RUN_DIR = os.environ.get("HANDS_RUN_DIR", os.path.join(HERE, "run"))
HZ = 30.0
N = 11
OPEN = [0.0] * N
# Order: index 2, middle 2, ring 2, pinky 2, thumb swing, thumb bend 2
LO = [0.0] * 8 + [-500.0, 0.0, 0.0]
HI = [1000.0] * 8 + [500.0, 1000.0, 1000.0]
FINGERS = ("index", "middle", "ring", "pinky", "thumb")
JOINTS = ("index_1", "index_2", "middle_1", "middle_2", "ring_1", "ring_2", "pinky_1", "pinky_2", "thumb_swing", "thumb_1", "thumb_2")
TAXELS = (50, 50, 50, 50, 127)      # sensing points per finger, in the order the SDK returns them
FAIL_LIMIT = 15        # consecutive failures (about 0.5 s) before "fault"
M = 7                  # motors: index, middle, ring, pinky, thumb swing, thumb, thumb tip
MOTOR_MAX = (6500, 6500, 6500, 6500, 9600, 8700, 12000)     # about full travel, measured by moving the fingers
OPEN_MOTORS = [0.0, 0.0, 0.0, 0.0, 5000.0, 0.0, 0.0]        # open hand; init replaces it with the measured one
CLOSED_EPS = 330.0     # a finger or thumb motor this far from open: the hand may be holding something (5 % of the travel)


def load_config():
    with open(os.path.join(HERE, "config.json")) as f:
        return json.load(f)


def clip(values):
    if len(values) != N:
        raise ValueError(f"a pose needs {N} numbers, got {len(values)}")
    out = [float(v) for v in values]
    if not all(math.isfinite(v) for v in out):
        raise ValueError("pose contains an invalid number")
    return [min(max(v, lo), hi) for v, lo, hi in zip(out, LO, HI)]


# Motor position against joint angle, measured by moving a finger by hand with the motors off: first joint, second joint.
FIRST = ((0, 0), (60, 60), (132, 450), (201, 960), (268, 1420), (337, 1880), (417, 2450), (554, 3450), (702, 4550), (838, 5540), (1000, 6500))
SECOND = ((0, 0), (91, 148), (179, 316), (349, 742), (421, 968), (509, 1288), (584, 1598), (865, 3333), (1000, 4200))


def interpolate(table, x):
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (max(x, x0) - x0) / (x1 - x0)
    return table[-1][1]


def zero_fits(motors, joints):
    """Whether the motor positions agree with the joint angles. The joint sensors are absolute, the motors count from
    where they were at power-up, so they agree only if the zero from homing (or a power-up in the home pose) is valid."""
    for k in range(4):
        second = interpolate(SECOND, joints[2 * k + 1])
        if abs(motors[k] - interpolate(FIRST, joints[2 * k]) - second) > 350 + second / 2:
            return False
    return abs(motors[4] - 9.8 * (joints[8] + 500)) < 450 and abs(motors[5] - 8.9 * joints[9]) < 450 and abs(motors[6] - 11.2 * joints[10]) < 700


def clip_motors(values):
    if len(values) != M or not all(math.isfinite(float(v)) for v in values):
        raise ValueError(f"a pose needs {M} motor positions")
    return [min(max(float(v), 0.0), float(top)) for v, top in zip(values, MOTOR_MAX)]


def ramp(a, b, seconds):
    n = max(int(seconds * HZ), 1)
    return [[x + (y - x) * (0.5 - 0.5 * math.cos(math.pi * (i + 1) / n)) for x, y in zip(a, b)] for i in range(n)]


def usb_id(port):
    """'vid:pid' of the USB device behind a serial port (ttyACM and ttyUSB sit at different sysfs depths)."""
    d = os.path.realpath(f"/sys/class/tty/{os.path.basename(port)}/device")
    while len(d) > 5:
        try:
            with open(d + "/idVendor") as v, open(d + "/idProduct") as p:
                return f"{v.read().strip()}:{p.read().strip()}"
        except OSError:
            d = os.path.dirname(d)
    return None


def find_port(want):
    ports = [p for p in sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")) if usb_id(p) == want]
    if len(ports) != 1:
        raise RuntimeError(f"no serial port with USB ID {want}" if not ports else f"several {want} ports: {ports}, use --port")
    return ports[0]


class RealHand:
    def __init__(self, side, port):
        from pxdex.dh15 import ControlMode, Dex15MotorCurrent, Dex15MotorPosition, Dex15MotorSpeed, DexH15Control
        self.ControlMode, self.Cur, self.Spd, self.Pos = ControlMode, Dex15MotorCurrent, Dex15MotorSpeed, Dex15MotorPosition
        self.port, self.h = port, DexH15Control()
        self.usb = os.path.basename(os.path.realpath(port)).startswith("ttyACM")
        self.link = "USB" if self.usb else "RS485"
        ok, self.addr = self.h.openUsbDevice(port) if self.usb else self.h.connectModbusAuto(port)
        if not ok:
            raise RuntimeError(f"no hand on {port} ({self.link}): check 48 V power, wiring, and other programs using the port")
        kind = self.h.getHandType(self.addr).name
        if kind != {"left": "LEFT_HAND", "right": "RIGHT_HAND"}[side]:
            self.disconnect()
            raise RuntimeError(f"{port} is a {kind}, expected the {side} hand")
        self.serial = self.h.getDeviceSN(self.addr)
        self.limits_file = os.path.join(RUN_DIR, f"{side}.limits.json")

    def enabled(self):
        return bool(self.h.isMotorEnabled(self.addr))

    def health(self):
        faults = [f"{e.finger_name}/{e.motor_ID}/{e.error_code.name}" for e in self.h.getFaultCode(self.addr)]
        return int(self.h.checkHandStatus(self.addr)), faults

    def home(self):
        """Home and clear faults. The fingers move and end up open."""
        h, a = self.h, self.addr
        if h.isMotorEnabled(a) and not h.disableMotor(a):
            raise RuntimeError("could not disable the motors")
        if h.initMotorPosition(a) != 1:
            self.unstick()
            raise RuntimeError("homing failed (initMotorPosition), motors released")
        h.clearFaultCode(a)
        time.sleep(0.5)
        status, faults = self.health()
        if status != 1:
            raise RuntimeError(f"status {status} after homing (1 is normal), faults {faults}")

    def unstick(self):
        """A failed homing leaves one motor pushing at full current, and disabling does not stop it. Commanding the
        present position and then disabling does."""
        h, a = self.h, self.addr
        here = clip_motors(self.motors())
        h.setMotorControlMode(a, self.ControlMode.POSITION_CONTROL_MODE)
        h.enableMotor(a)
        for _ in range(20):
            self.command(here)
            time.sleep(0.05)
        h.disableMotor(a)

    def zero_known(self):
        try:
            joints = self.joints()
            return bool(joints) and self.health()[0] == 1 and zero_fits(self.motors(), joints)
        except Exception:
            return False

    def _limits(self, cfg, attr):
        return [int(getattr(cfg, f"motor{i}_{attr}")) for i in range(1, 8)]

    def _make(self, cls, attr, values):
        c = cls()
        for i, v in enumerate(values, 1):
            setattr(c, f"motor{i}_{attr}", int(v))
        return c

    def enable(self, speed, current):
        """Lower the speed/current limits (never raise them) and enable. The old limits are restored on stop."""
        h, a = self.h, self.addr
        if os.path.exists(self.limits_file):
            with open(self.limits_file) as f:
                old = json.load(f)
        else:
            old = {"speed": self._limits(h.getMotorMaxVelocityConfig(a), "speed"),
                   "current": self._limits(h.getMotorMaxCurrentConfig(a), "current")}
            with open(self.limits_file, "w") as f:
                json.dump(old, f)
        low = lambda vals, cap: [min(v, cap) if v > 0 else cap for v in vals]
        if not h.setMotorMaxVelocity(a, self._make(self.Spd, "speed", low(old["speed"], speed))) or \
           not h.setMotorMaxCurrent(a, self._make(self.Cur, "current", low(old["current"], current))):
            raise RuntimeError("could not set the speed/current limits")
        if not h.setMotorControlMode(a, self.ControlMode.POSITION_CONTROL_MODE):
            raise RuntimeError("could not switch to position mode")
        if not h.enableMotor(a):
            raise RuntimeError("could not enable the motors")

    def disable(self):
        h, a = self.h, self.addr
        if not h.disableMotor(a):
            raise RuntimeError("could not disable the motors")
        if os.path.exists(self.limits_file):
            with open(self.limits_file) as f:
                old = json.load(f)
            if h.setMotorMaxVelocity(a, self._make(self.Spd, "speed", old["speed"])) and \
               h.setMotorMaxCurrent(a, self._make(self.Cur, "current", old["current"])):
                os.remove(self.limits_file)

    def command(self, motors):
        return self.h.setMotorTargetPosition(self.addr, self._make(self.Pos, "pos", [round(v) for v in motors])) == 1

    def motors(self):
        return [float(v) for v in self._limits(self.h.getMotorPosition(self.addr), "pos")]

    def go_open(self):
        """After homing: to the open pose, which is given in joint angles. Returns its motor positions."""
        for v in ramp(clip(self.joints() or OPEN), OPEN, 1.0) + [OPEN] * 60:
            if self.h.setJointPositionsAngle(self.addr, v) != 1:
                raise RuntimeError("could not open the hand after homing")
            time.sleep(1 / HZ)
            now = self.motors()
            if v is OPEN and max(abs(a - b) for a, b in zip(now, last)) < 3:
                break
            last = now
        return clip_motors(now)

    def joints(self):
        ok, v = self.h.getJointPositionsAngle(self.addr)
        return [float(x) for x in v] if ok == 1 and len(v) == N else None

    def sensors(self):
        ok, cur = self.h.getMotorActualCurrent(self.addr)
        return {"motor_current": self._limits(cur, "current") if ok == 1 else None,
                "temperature": [round(t.temperature, 1) for t in self.h.getTemperature(self.addr)],
                "force_z": [p.z for p in self.h.getFingerResultantForce(self.addr)]}

    def sample(self, joints):
        """One row for the record: joints, motor position/current/velocity, temperatures, force per finger, taxels."""
        h, a = self.h, self.addr
        total, points, temps = h.getAllTactileData(a)
        pos, (_, cur), (_, vel) = h.getMotorPosition(a), h.getMotorActualCurrent(a), h.getMotorActualVelocity(a)
        q = (self.joints() if joints else None) or [None] * N
        return (q, self._limits(pos, "pos") + self._limits(cur, "current") + self._limits(vel, "speed")
                + [round(t.temperature, 1) for t in temps], [v for p in total for v in (p.x, p.y, p.z)], [v for p in points for v in (p.x, p.y, p.z)])

    def disconnect(self):
        return self.h.disconnectUsb() if self.usb else self.h.disconnectModbus()


class DryHand:
    """Stand-in without hardware. Files in run/ simulate faults: <side>.break, <side>.nodata, <side>.homefail; a valid
    zero: <side>.zero; and fingers shaped by hand while the motors are off: <side>.shape with 7 motor positions."""
    port, link, serial = "dry", "DRY", "DRY"

    def __init__(self, side, port=None):
        self.m, self.file = [0.0] * M, os.path.join(RUN_DIR, f"{side}.dry.json")
        self.break_file = os.path.join(RUN_DIR, f"{side}.break")
        if os.path.exists(self.break_file):
            raise RuntimeError("(dry run) no connection")
        self.on = False
        if os.path.exists(self.file):   # the hand keeps its state when the process restarts
            with open(self.file) as f:
                self.m, self.on = json.load(f)

    def _save(self):
        with open(self.file, "w") as f:
            json.dump([self.m, self.on], f)

    def enabled(self):
        return self.on

    def health(self):
        return 1, []

    def home(self):
        time.sleep(0.3)
        if os.path.exists(self.break_file.replace(".break", ".homefail")):
            raise RuntimeError("(dry run) homing failed")
        self.m, self.on = [0.0] * M, False
        self._save()

    def enable(self, speed, current):
        self.on = True
        self._save()

    def disable(self):
        self.on = False
        self._save()

    def zero_known(self):
        return os.path.exists(self.break_file.replace(".break", ".zero"))

    def go_open(self):
        self.m = list(OPEN_MOTORS)
        self._save()
        return list(self.m)

    def motors(self):
        if os.path.exists(self.break_file.replace(".break", ".nodata")):
            raise RuntimeError("(dry run) no data")
        shape = self.break_file.replace(".break", ".shape")
        if not self.on and os.path.exists(shape):
            with open(shape) as f:
                self.m = json.load(f)
        return list(self.m)

    def command(self, motors):
        if os.path.exists(self.break_file):
            return False
        self.m = list(motors)
        self._save()
        return True

    def joints(self):
        return [v for k in range(4) for v in (self.m[k] / 6.5, 0.0)] + [self.m[4] / 9.6 - 500, self.m[5] / 8.7, self.m[6] / 12]

    def sample(self, joints):
        return self.joints(), [round(v) for v in self.m] + [0] * 14 + [25.0] * 5, [0] * 15, [0] * 3 * sum(TAXELS)

    def sensors(self):
        return {"motor_current": [0] * 7, "temperature": [25.0] * 5, "force_z": [0] * 5}

    def disconnect(self):
        return True


class Controller:
    def __init__(self, side, connect, cfg):
        self.side, self.connect, self.cfg = side, connect, cfg
        self.hand = hand = connect()
        self.plan, self.fails, self.error = [], 0, None
        self.pose, self.fraction = None, 0.0
        self.running, self.measured = True, {}
        self.on = hand.enabled()
        self.homed = self.on or hand.zero_known()
        self.cmd, self.open = list(OPEN_MOTORS), list(OPEN_MOTORS)
        if self.on:
            # The previous process died with the motors on: keep sending its last command. Not the measured
            # positions: they are smaller while holding something, so sending them would release the grip force.
            self.cmd, self.open, self.pose, self.fraction = self.load_last()
            print("motors already on, taking over", self.pose, [round(v) for v in self.cmd], flush=True)
        else:
            self.forget_last()
        self.t_hold = self.t_monitor = self.t_reconnect = 0.0
        self.record, self.rows, self.missed, self.t_flush = None, 0, 0, 0.0
        self.captured = None

    # ---- last command that worked, kept in a file for a restart after a crash
    def last_file(self):
        return os.path.join(RUN_DIR, f"{self.side}.last.json")

    def save_last(self):
        tmp = self.last_file() + ".tmp"
        with open(tmp, "w") as f:
            json.dump([self.cmd, self.open, self.pose, self.fraction], f)
        os.replace(tmp, self.last_file())

    def forget_last(self):
        if os.path.exists(self.last_file()):
            os.remove(self.last_file())

    def load_last(self):
        try:
            with open(self.last_file()) as f:
                cmd, opened, pose, fraction = json.load(f)
            return clip_motors(cmd), clip_motors(opened), pose, fraction
        except (OSError, ValueError, TypeError):
            pass
        try:                     # enabled by another program: only the measured positions are known
            return clip_motors(self.hand.motors()), list(OPEN_MOTORS), "takeover", 0.0
        except Exception:
            raise RuntimeError("motors are on, but neither the last command nor their position is known; not taking over")

    def closed(self):
        """Whether the hand is commanded closed (thumb swing ignored)."""
        end = self.plan[-1] if self.plan else self.cmd
        return self.on and any(v - o > CLOSED_EPS for pose in (self.cmd, end) for i, (v, o) in enumerate(zip(pose, self.open)) if i != 4)

    def state(self):
        if not self.on:
            return "relaxed" if self.homed else "connected"
        if self.fails >= FAIL_LIMIT:
            return "fault"
        if self.plan:
            return "moving"
        return "holding" if self.closed() else "ready"

    # ---- commands
    def do_status(self, _):
        return {}

    def do_init(self, _):
        if self.closed():
            raise RuntimeError("hand is closed, homing would let go. Run open first")
        self.plan, self.on, self.homed = [], False, False
        self.forget_last()
        if self.hand.zero_known():
            print("zero still valid, homing skipped", flush=True)
        else:
            try:
                self.hand.home()
            except RuntimeError:
                if not self.hand.zero_known():
                    raise
                print("homing failed, but the zero is valid", flush=True)
        self.hand.enable(self.cfg["speed"], self.cfg["current"])
        self.open = self.hand.go_open()
        self.cmd = list(self.open)
        self.on, self.homed, self.fails, self.error = True, True, 0, None
        self.pose, self.fraction = None, 0.0
        self.save_last()

    def engage(self):
        """Motors on again after relax, at the present position: no motion."""
        self.cmd = clip_motors(self.hand.motors())
        self.hand.enable(self.cfg["speed"], self.cfg["current"])
        self.on, self.fails, self.error = True, 0, None
        self.save_last()

    def do_relax(self, req):
        """Motors off, so that the fingers can be shaped by hand. The position is still tracked."""
        if not self.homed:
            raise RuntimeError("not homed, run init first")
        if self.closed() and not req.get("empty"):
            raise RuntimeError("hand is closed, relaxing would let go. Run open first")
        self.plan = []
        if self.on:
            self.hand.disable()
            self.on = False
            self.forget_last()
        self.pose, self.fraction = None, 0.0

    def do_capture(self, _):
        """Read the pose shaped by hand, then hold it. Refused while the fingers still move."""
        if not self.homed:
            raise RuntimeError("not homed, run init first")
        if self.plan or self.fails >= FAIL_LIMIT:
            raise RuntimeError("the hand is moving or not answering, try again")
        seen = []
        for _ in range(6):
            seen.append(self.hand.motors())
            time.sleep(0.05)
        if max(max(v) - min(v) for v in zip(*seen)) > 60:
            raise RuntimeError("the fingers still move, keep them still and save again")
        self.captured = {"motors": [round(v) for v in clip_motors(seen[-1])], "joints": [round(v) for v in self.hand.joints() or []]}
        if not self.on:
            self.engage()
        self.pose, self.fraction = "grasp", 1.0

    def do_goto(self, req):
        if not self.homed:
            raise RuntimeError("not homed, run init first")
        if self.state() == "fault":
            raise RuntimeError(f"no communication, still retrying: {self.error}")
        fraction = float(req.get("fraction", 1.0))
        seconds = float(req["seconds"])
        if not 0.0 <= fraction <= 1.3 or not 0.5 <= seconds <= 20.0:
            raise ValueError("fraction must be 0 to 1.3, seconds 0.5 to 20")
        grasp = clip_motors(req["motors"]) if fraction > 0 else self.open
        target = clip_motors([o + (g - o) * fraction for o, g in zip(self.open, grasp)])      # fraction 0 is open, 1 the pose
        if not self.on:
            self.engage()
        self.plan = ramp(self.cmd, target, seconds)
        self.pose, self.fraction = req.get("name", "custom"), fraction

    def do_record(self, req):
        """Write a row per tick to a new CSV file, until record_stop."""
        if self.record:
            raise RuntimeError("already recording")
        _, _, total, points = self.hand.sample(False)
        if len(total) != 15 or len(points) != 3 * sum(TAXELS):
            raise RuntimeError(f"unexpected tactile data: {len(total)} and {len(points)} values")
        head = ["time", "mono", "read_ms", "state", "pose", "fraction", "hand_status"] + [f"q_{j}" for j in JOINTS]
        head += [f"motor{i}_{k}" for k in ("cmd", "pos", "current", "velocity") for i in range(1, 8)] + [f"temp_{f}" for f in FINGERS]
        head += [f"force_{f}_{c}" for f in FINGERS for c in "xyz"]
        head += [f"tac_{f}_{i:03d}_{c}" for f, n in zip(FINGERS, TAXELS) for i in range(n) for c in "xyz"]
        self.record = open(req["file"], "x")
        self.record.write(",".join(head) + "\n")
        self.rows = self.missed = 0

    def do_record_stop(self, _):
        if self.record:
            self.record.close()
            self.record = None

    def write_row(self, now):
        t = time.perf_counter()
        try:
            q, motors, total, points = self.hand.sample(self.homed)
        except Exception:
            self.missed += 1
            return
        ms = (time.perf_counter() - t) * 1000
        row = [f"{time.time():.6f}", f"{now:.6f}", f"{ms:.1f}", self.state(), self.pose or "", self.fraction, self.measured.get("hand_status", "")]
        row += ["" if v is None else round(v, 1) for v in q] + [round(v) if self.on else "" for v in self.cmd] + motors + total + points
        try:
            self.record.write(",".join(map(str, row)) + "\n")
            self.rows += 1
            if now - self.t_flush > 1:
                self.record.flush()
                self.t_flush = now
        except OSError as e:           # disk full: give up the record, never the hand
            print("record stopped:", e, flush=True)
            self.record = None

    def do_stop(self, _):
        if self.closed():
            raise RuntimeError("hand is closed, stopping would let go. Run open first")
        if self.on:
            self.hand.disable()
            self.on = self.homed = False
            self.forget_last()
        self.do_record_stop(None)
        self.running = False

    # ---- periodic work
    def reconnect(self):
        """Drop the old connection and open a new one: a replugged USB device invalidates the old handle."""
        try:
            self.hand.disconnect()
        except Exception:
            pass
        try:
            self.hand = self.connect()
            if self.hand.enabled():
                self.fails, self.error = 0, None
                print("reconnected, motors still on, keep holding", flush=True)
            elif self.homed and not self.on and self.hand.zero_known():
                self.fails, self.error = 0, None
                print("reconnected, still relaxed", flush=True)
            else:
                self.on, self.homed, self.fails = False, False, 0
                self.forget_last()
                self.error = "reconnected, but the motors are off (power lost?): run init again"
                print(self.error, flush=True)
        except Exception as e:
            self.error = f"reconnect failed: {e}"

    def tick(self, now):
        if self.fails >= FAIL_LIMIT:
            if now - self.t_reconnect >= 2.0:
                self.reconnect()
                self.t_reconnect = time.monotonic()
        elif self.on and (self.plan or now - self.t_hold >= 0.1):
            self.t_hold = now
            want = self.plan[0] if self.plan else self.cmd
            try:
                ok, why = self.hand.command(want), "motor command failed"
            except Exception as e:
                ok, why = False, f"{type(e).__name__}: {e}"
            if ok:
                self.cmd, self.fails, self.error = list(want), 0, None
                if self.plan:
                    self.plan.pop(0)
                    self.save_last()
            else:
                self.fails += 1
                self.error = why
                if self.fails == FAIL_LIMIT:
                    self.plan = []      # stay here; do not resume the motion after recovery
                    print("communication lost:", why, flush=True)
        if self.record and self.fails < FAIL_LIMIT:
            self.write_row(now)
        if self.fails < FAIL_LIMIT and now - self.t_monitor >= 0.5:
            self.t_monitor = now
            try:
                joints = self.hand.joints() if self.homed else None   # meaningless before homing, and may fail
                status, faults = self.hand.health()
                self.measured = {"joints": joints and [round(v) for v in joints], "hand_status": status,
                                 "faults": faults, "motors": [round(v) for v in self.hand.motors()], **self.hand.sensors()}
                if not self.on:
                    self.fails, self.error = 0, None if self.homed else self.error
            except Exception as e:
                self.measured["read_error"] = f"{type(e).__name__}: {e}"
                if not self.on:            # nothing is commanded, so a lost connection shows only here
                    self.fails += FAIL_LIMIT // 3

    def snapshot(self):
        return {"side": self.side, "state": self.state(), "pose": self.pose, "fraction": self.fraction,
                "command": [round(v) for v in self.cmd], "open": [round(v) for v in self.open], "captured": self.captured, "error": self.error, "port": self.hand.port,
                "link": self.hand.link, "serial": self.hand.serial, "pid": os.getpid(),
                "recording": bool(self.record), "rows": self.rows, "missed": self.missed, **self.measured}

    def handle(self, conn):
        conn.settimeout(0.2)
        try:
            data = b""
            while not data.endswith(b"\n"):
                part = conn.recv(4096)
                if not part:
                    return
                data += part
            req = json.loads(data)
            op = req.get("op")
            fn = getattr(self, f"do_{op}", None)
            try:
                if fn is None:
                    raise ValueError(f"unknown command {op}")
                fn(req)
                reply = {"ok": True}
            except Exception as e:
                reply = {"ok": False, "why": str(e)}
            if op != "status":
                print(time.strftime("%H:%M:%S"), op, req.get("name", ""), req.get("fraction", ""), reply, flush=True)
            conn.sendall((json.dumps({**reply, **self.snapshot()}, ensure_ascii=False) + "\n").encode())
        except (OSError, ValueError) as e:
            print("bad request:", e, flush=True)
        finally:
            conn.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--side", required=True, choices=["left", "right"])
    ap.add_argument("--port", help="serial port; default: find it by the USB ID in config.json")
    ap.add_argument("--dry", action="store_true", help="no hardware, dry run")
    args = ap.parse_args()

    os.makedirs(RUN_DIR, exist_ok=True)
    lock = open(os.path.join(RUN_DIR, f"{args.side}.lock"), "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        sys.exit(f"the {args.side} controller is already running")

    cfg = load_config()

    def connect():
        if args.dry:
            return DryHand(args.side)
        return RealHand(args.side, args.port or find_port(cfg["usb_id"][args.side]))

    try:
        ctl = Controller(args.side, connect, cfg)
    except Exception as e:
        sys.exit(f"connection failed: {e}")
    hand = ctl.hand

    path = os.path.join(RUN_DIR, f"{args.side}.sock")
    if os.path.exists(path):
        os.remove(path)
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(path)
    os.chmod(path, 0o600)
    srv.listen(8)

    # Losing the terminal or Ctrl-C must not affect the hand. SIGTERM exits without disabling the motors.
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    print(time.strftime("%F %T"), f"{args.side} connected {hand.link} {hand.port} {hand.serial}, state {ctl.state()}", flush=True)

    t_next = time.monotonic()
    while ctl.running:
        r, _, _ = select.select([srv], [], [], max(0.0, t_next - time.monotonic()))
        if r:
            ctl.handle(srv.accept()[0])
        now = time.monotonic()
        if now >= t_next:
            ctl.tick(now)
            t_next = max(t_next + 1.0 / HZ, now)
    srv.close()
    os.remove(path)
    print("stopped, disconnected:", ctl.hand.disconnect(), flush=True)


if __name__ == "__main__":
    main()
