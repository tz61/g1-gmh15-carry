#!/usr/bin/env python3
"""Command line for both GMH15 hands and the G1's arms. Runs on the G1; on the Mac use mac/hands with the same arguments.

    hands.py start [--dry]     start the hand and arm controllers (connect only, no motion)
    hands.py status            show the state, no motion
    hands.py init              home and enable, fingers move; once after every hand power-up
    hands.py grip              close to the saved grasp and keep holding (grasp is the same command)
    hands.py open              let go
    hands.py relax             motors off, hands open: shape the fingers by hand into the grasp you want
    hands.py relax --empty     the same from the closed grasp, to adjust it; whatever is in the hands drops
    hands.py save              store that shape as the grasp and hold it; each hand has its own (grasp.json)
    hands.py raise             both arms to the low point, palms up under the table; from lift: back down to it
    hands.py lift              from there 13 cm straight up; both hold until the next command, in R1+X or R1+Y mode
    hands.py lower             arms down to the sides, the stock controller has them again; hands must be open
    hands.py stop              with open hands and lowered arms: disable the motors and quit the controllers
    hands.py record start [name]   record the robot and both hands to records/<time>_<name>/
    hands.py record stop           end the record
    hands.py console           keyboard console (default)
    hands.py log               controller logs

    --side left|right          one hand only (default both: if one is not ready, neither moves)
    --fraction 0.9             how far grip closes: 1 is the saved grasp, above 1 squeezes harder, max 1.3
"""
import argparse
import json
import os
import re
import select
import signal
import socket
import subprocess
import sys
import termios
import time
import tty
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.realpath(__file__))
RUN_DIR = os.environ.get("HANDS_RUN_DIR", os.path.join(HERE, "run"))
GRASP_FILE = os.environ.get("HANDS_GRASP_FILE", os.path.join(HERE, "grasp.json"))
REC_DIR = os.environ.get("HANDS_RECORD_DIR", os.path.join(HERE, "records"))
SDK_HOME = os.environ.get("GMH15_HOME", os.path.expanduser("~/gmh15"))
NAME = {"left": "LEFT ", "right": "RIGHT"}
STATE = {"connected": "connected, not homed", "ready": "open, ready", "relaxed": "RELAXED, shape the fingers", "moving": "moving", "holding": "HOLDING",
         "fault": "NO COMMUNICATION", "down": "controller not running"}


def load_config():
    with open(os.path.join(HERE, "config.json")) as f:
        return json.load(f)


def ask(side, req, timeout=15.0):
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
            s.settimeout(timeout)
            s.connect(os.path.join(RUN_DIR, f"{side}.sock"))
            s.sendall((json.dumps(req) + "\n").encode())
            data = b""
            while not data.endswith(b"\n"):
                part = s.recv(65536)
                if not part:
                    break
                data += part
        return json.loads(data)
    except (FileNotFoundError, ConnectionRefusedError):
        return {"ok": False, "side": side, "state": "down", "why": "controller not running, run start first"}
    except (OSError, ValueError) as e:
        return {"ok": False, "side": side, "state": "down", "why": f"controller does not answer: {e}"}


def ask_all(sides, req):
    """req is one request for all, or a dict with one per side."""
    with ThreadPoolExecutor(len(sides)) as ex:
        return list(ex.map(lambda s: ask(s, req if "op" in req else req[s]), sides))


def act(sides, req, allowed):
    """Check that every hand can do it, then send to all at once; if one cannot, none moves. Returns (ok, message)."""
    before = ask_all(sides, {"op": "status"})
    bad = [f"{r['side']}: {r.get('why') if r['state'] == 'down' else STATE[r['state']]}"
           + (f" ({r['error']})" if r.get("error") else "") for r in before if r["state"] not in allowed]
    if bad:
        hint = ". For the other hand only: --side left or --side right" if len(bad) < len(sides) else ""
        return False, "nothing done. " + "; ".join(bad) + hint
    bad = [f"{r['side']}: {r['why']}" for r in ask_all(sides, req) if not r["ok"]]
    return (False, "; ".join(bad)) if bad else (True, "")


MOVABLE = ("ready", "holding", "moving", "relaxed")


def load_grasp():
    try:
        with open(GRASP_FILE) as f:
            return json.load(f)
    except FileNotFoundError:
        return {}


def do_relax(sides, empty=False):
    closed = [s for s in sides if ask(s, {"op": "status"})["state"] in ("holding", "moving")]
    if closed and not empty:
        return False, (f"nothing done. Closed: {', '.join(closed)}. Relaxing drops whatever is in the hand. "
                       "Run open first, or if the hands are empty and you want to keep the shape: relax --empty")
    return act(sides, {"op": "relax", "empty": empty}, ("ready", "relaxed", "holding") if empty else ("ready", "relaxed"))


def do_save(sides):
    ok, why = act(sides, {"op": "capture"}, ("relaxed", "ready", "holding"))
    if not ok:
        return ok, why
    grasp = load_grasp()
    for r in ask_all(sides, {"op": "status"}):
        grasp[r["side"]] = {**r["captured"], "saved": time.strftime("%F %T")}
    with open(GRASP_FILE + ".tmp", "w") as f:
        f.write("{\n" + ",\n".join(f'  "{s}": {json.dumps(g)}' for s, g in sorted(grasp.items())) + "\n}\n")
    os.replace(GRASP_FILE + ".tmp", GRASP_FILE)
    return True, ""


def ask_arms(line, timeout=5.0):
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
            s.settimeout(timeout)
            s.connect(os.path.join(RUN_DIR, "arms.sock"))
            s.sendall((line + "\n").encode())
            data = b""
            while not data.endswith(b"\n"):
                part = s.recv(65536)
                if not part:
                    break
                data += part
        return json.loads(data)
    except (FileNotFoundError, ConnectionRefusedError):
        return {"ok": False, "state": "down", "why": "arm controller not running, run start first"}
    except (OSError, ValueError) as e:
        return {"ok": False, "state": "down", "why": f"arm controller does not answer: {e}"}


def do_arms(op, cfg):
    if op == "lower" and any(ask(s, {"op": "status"})["state"] in ("holding", "moving", "fault") for s in ("left", "right")):
        return False, "nothing done. A hand is closed or not answering: put the table down and open the hands first"
    if op == "lift" and ask_arms("status")["state"] == "off":
        return False, "nothing done. The arms are at the sides, go to the low point first: raise"
    path = cfg["arm_path"] + ([cfg["arm_lift"]] if op != "raise" else [])     # lift is one waypoint above the low point
    r = ask_arms(f"{'raise' if op == 'lift' else op} {len(path)} " + " ".join(str(float(v)) for point in path for v in point))
    return r["ok"], r["why"]


def describe_arms(r, cfg):
    text = {"off": "down, stock controller", "holding": "HOLDING", "down": "controller not running"}.get(r["state"], r["state"])
    if r["state"] == "holding":
        for name, pose in (("LOW POINT", cfg["arm_path"][-1]), ("LIFTED", cfg["arm_lift"])):
            if max(abs(a - b) for a, b in zip(pose, r["target"])) < 0.02:
                text = f"{name}, HOLDING"
    line = f"ARMS   {text}"
    if r["state"] != "down":
        worst = max(abs(a - b) for a, b in zip(r["target"], r["q"])) if r["state"] != "off" else 0
        line += f"  [FSM {r['fsm']}, tilt {r['tilt'][0]:+.2f} {r['tilt'][1]:+.2f}, off target {worst:.2f} rad]"
    return line + (f"\n      ! {r['error']}" if r.get("error") else "")


def alive(pid):
    try:
        with open(f"/proc/{pid}/stat") as f:
            return f.read().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError:
        return False


def recording():
    """The running record {dir, pid, start, sides}, or None."""
    try:
        with open(os.path.join(RUN_DIR, "record.json")) as f:
            r = json.load(f)
        return r if alive(r["pid"]) else None
    except (OSError, ValueError, KeyError):
        return None


def measure(path):
    """Rows of a recorded file and the seconds between its first and last row (column mono)."""
    rows, first, last = 0, None, None
    with open(path) as f:
        next(f, None)
        for line in f:
            if line.endswith("\n"):
                rows += 1
                last = line
                first = first or line
    return rows, float(last.split(",", 2)[1]) - float(first.split(",", 2)[1]) if rows > 1 else 0.0


def do_record_start(cfg, name="", dry=False):
    if recording():
        return False, "already recording: " + recording()["dir"]
    if name and not re.fullmatch(r"[A-Za-z0-9_-]{1,40}", name):
        return False, "use only letters, digits, - and _ in the name"
    binary = os.path.join(HERE, "build", "robot_log")
    if not os.path.exists(binary):
        return False, "robot_log is not built, run setup.sh"
    os.makedirs(RUN_DIR, exist_ok=True)
    folder = os.path.join(REC_DIR, time.strftime("%Y%m%d_%H%M%S") + (f"_{name}" if name else ""))
    os.makedirs(folder)
    with open(os.path.join(RUN_DIR, "record.log"), "a") as log:
        p = subprocess.Popen([binary, os.path.join(folder, "robot.csv"), str(cfg["record_hz"]), "--dry" if dry else cfg["interface"]],
                             stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    end = time.monotonic() + 7
    while not (os.path.exists(folder + "/robot.csv") and os.path.getsize(folder + "/robot.csv")):
        if p.poll() is not None or time.monotonic() > end:
            p.terminate()
            return False, f"the robot recorder did not start: {log_tail('record', 1).strip()}"
        time.sleep(0.05)
    started = time.time()
    both = ("left", "right")
    replies = dict(zip(both, ThreadPoolExecutor(2).map(lambda s: ask(s, {"op": "record", "file": f"{folder}/{s}_hand.csv"}), both)))
    got = [s for s in both if replies[s]["ok"]]
    info = {"dir": folder, "pid": p.pid, "start": started, "sides": got}
    with open(os.path.join(RUN_DIR, "record.json"), "w") as f:
        json.dump(info, f)
    meta = {"start": time.strftime("%F %T %z"), "name": name, "robot_hz": cfg["record_hz"], "config": cfg,
            "hands": {s: replies[s].get("serial") if s in got else f"not recorded: {replies[s]['why']}" for s in both},
            "units": {"robot": "rad, rad/s, Nm, C, V; battery_current mA, battery_voltage mV", "hand force_*": "0.1 N, z is the normal force",
                      "hand cmd_*, q_*": "0-1000 of the range, thumb_swing -500-500", "hand tac_*, motor*": "raw SDK values"},
            "time": "time: wall clock of the G1 in s since 1970; mono: its monotonic clock, the same in all files"}
    with open(folder + "/meta.json", "w") as f:
        json.dump(meta, f, indent=1)
    lost = [f"{s} hand not recorded: {replies[s]['why']}" for s in both if s not in got]
    return True, "; ".join(lost)


def do_record_stop():
    r = recording()
    if not r:
        return False, "not recording"
    replies = {s: ask(s, {"op": "record_stop"}) for s in r["sides"]}
    os.kill(r["pid"], signal.SIGTERM)
    end = time.monotonic() + 5
    while alive(r["pid"]) and time.monotonic() < end:
        time.sleep(0.05)
    os.remove(os.path.join(RUN_DIR, "record.json"))
    folder = r["dir"]
    found = {n: measure(f"{folder}/{n}.csv") for n in ["robot"] + [f"{s}_hand" for s in r["sides"]]}
    rows, seconds = {n: k for n, (k, _) in found.items()}, found["robot"][1]
    with open(folder + "/meta.json") as f:
        meta = json.load(f)
    meta.update(stop=time.strftime("%F %T %z"), seconds=round(seconds, 1), rows=rows, missed={s: x.get("missed") for s, x in replies.items()})
    with open(folder + "/meta.json", "w") as f:
        json.dump(meta, f, indent=1)
    with open(os.path.join(RUN_DIR, "last_record"), "w") as f:
        f.write(os.path.basename(folder) + "\n")
    size = sum(e.stat().st_size for e in os.scandir(folder)) / 1e6
    print(f"recorded {seconds:.1f} s, {size:.1f} MB: {folder}")
    for n, (k, t) in found.items():
        print(f"  {n + '.csv':15s} {k} rows, {(k - 1) / t if t else 0:.0f} per second")
    return True, ""


def describe_record():
    r = recording()
    return [f"REC    {time.time() - r['start']:.0f} s  {os.path.basename(r['dir'])}  (robot{''.join(f', {s} hand' for s in r['sides'])})"] if r else []


def do_grip(sides, cfg, fraction=1.0, seconds=None):
    grasp = load_grasp()
    missing = [s for s in sides if s not in grasp]
    if missing:
        return False, f"nothing done. No grasp saved for: {', '.join(missing)}. Run relax, shape the fingers by hand, then save"
    return act(sides, {s: {"op": "goto", "name": "grasp", "motors": grasp[s]["motors"], "fraction": fraction,
                           "seconds": seconds or cfg["close_seconds"]} for s in sides}, MOVABLE)


def do_open(sides, cfg):
    return act(sides, {"op": "goto", "name": "open", "fraction": 0.0, "seconds": cfg["open_seconds"]}, MOVABLE)


def do_init(sides):
    return act(sides, {"op": "init"}, ("connected", "ready", "relaxed"))


def do_stop(sides):
    if recording():
        return False, "a record is running, end it first: record stop"
    up = [s for s in sides if ask(s, {"op": "status"})["state"] != "down"]
    if up:                                     # check the hands before stopping anything
        ok, why = act(up, {"op": "status"}, ("connected", "ready", "relaxed"))
        if not ok:
            return ok, why
    if len(sides) == 2:
        arms = ask_arms("quit")
        if not arms["ok"] and arms["state"] != "down":
            return False, arms["why"]
    return act(up, {"op": "stop"}, ("connected", "ready", "relaxed")) if up else (True, "")


def do_start(sides, dry=False):
    os.makedirs(RUN_DIR, exist_ok=True)
    env = dict(os.environ)
    env["LD_LIBRARY_PATH"] = f"{SDK_HOME}/sdk_root/usr/lib:{SDK_HOME}/deps:" + env.get("LD_LIBRARY_PATH", "")
    env["PYTHONPATH"] = f"{SDK_HOME}/pylib:" + env.get("PYTHONPATH", "")
    env["HANDS_RUN_DIR"] = RUN_DIR
    procs = {}
    for side in sides:
        if ask(side, {"op": "status"})["state"] != "down":
            continue
        with open(os.path.join(RUN_DIR, f"{side}.log"), "a") as log:
            procs[side] = subprocess.Popen(
                [sys.executable, "-u", os.path.join(HERE, "handd.py"), "--side", side] + (["--dry"] if dry else []),
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
    bad, deadline = [], time.monotonic() + 15
    for side, p in procs.items():
        while ask(side, {"op": "status"})["state"] == "down":
            if p.poll() is not None or time.monotonic() > deadline:
                bad.append(f"{side}: {log_tail(side, 1).strip()}")
                break
            time.sleep(0.1)
    if len(sides) == 2 and ask_arms("status")["state"] == "down":
        binary = os.path.join(HERE, "build", "armd")
        if not os.path.exists(binary):
            bad.append("arms: not built, run setup.sh")
        else:
            with open(os.path.join(RUN_DIR, "arms.log"), "a") as log:
                p = subprocess.Popen([binary, RUN_DIR, "--dry" if dry else load_config()["interface"]],
                                     stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            while ask_arms("status")["state"] == "down":
                if p.poll() is not None or time.monotonic() > deadline:
                    bad.append(f"arms: {log_tail('arms', 1).strip()}")
                    break
                time.sleep(0.1)
    return (False, "; ".join(bad)) if bad else (True, "")


def log_tail(side, n=15):
    try:
        with open(os.path.join(RUN_DIR, f"{side}.log"), errors="replace") as f:
            lines = [x for x in f if "urdf_parser" not in x and "does not exist" not in x]
        return "".join(lines[-n:])
    except FileNotFoundError:
        return "(no log)\n"


def describe(r):
    head = f"{NAME[r['side']]}  {STATE[r['state']]}"
    if r["state"] == "down":
        return head
    if r.get("pose") and r["state"] in ("moving", "holding"):
        head += f"  {r['pose']} x {r['fraction']:.2f}"
    lines = [f"{head}  [{r['link']} {r['port']} {r['serial']}]"]
    if r.get("joints"):
        if r["state"] != "relaxed":
            lines.append("      motor command  " + " ".join(f"{v:5d}" for v in r["command"]))
        lines.append("      motor position " + " ".join(f"{v:5d}" for v in r["motors"]))
        lines.append("      joints         " + " ".join(f"{v:5d}" for v in r["joints"]))
    if r.get("temperature"):
        lines.append(f"      force(0.1N) {r['force_z']}  max {max(r['temperature']):.0f}C  motor current {r['motor_current']}")
    if r.get("hand_status") not in (None, 1) or r.get("faults"):
        lines.append(f"      hand status {r.get('hand_status')} (1 is normal)  faults {r.get('faults')}")
    for k in ("error", "read_error"):
        if r.get(k):
            lines.append(f"      ! {r[k]}")
    return "\n".join(lines)


KEYS = ["hands:  g grip   o open (then y if holding)   ] tighter   [ looser   i home (then y)",
        "grasp:  x relax (then y), shape the fingers by hand, s save",
        "arms:   u low point   l lift 13 cm   d down to the sides (then y each)   r record start/stop   q quit"]


def console(sides, cfg):
    fd, old = sys.stdin.fileno(), termios.tcgetattr(sys.stdin.fileno())
    msg, confirm, fraction = "", None, 1.0
    try:
        tty.setcbreak(fd)
        held = [r["fraction"] for r in ask_all(sides, {"op": "status"}) if r["state"] == "holding" and r["fraction"]]
        fraction = held[0] if held else fraction      # continue from what the hands are doing now
        while True:
            replies = ask_all(sides, {"op": "status"})
            if confirm and time.monotonic() > confirm[1]:
                confirm, msg = None, "cancelled"
            lines = ["G1 + GMH15", *KEYS, ""] + describe_arms(ask_arms("status"), cfg).split("\n") + describe_record()
            for r in replies:
                lines += describe(r).split("\n")
            lines += ["", f"closing {fraction:.2f}   {msg}"]
            width = os.get_terminal_size().columns
            sys.stdout.write("\x1b[H" + "".join(x[:width - 1] + "\x1b[K\r\n" for x in lines) + "\x1b[J")
            sys.stdout.flush()
            if not select.select([fd], [], [], 0.3)[0]:
                continue
            data = os.read(fd, 1)
            if not data:
                return
            key = data.decode(errors="ignore")
            if confirm:
                action, confirm = confirm[0], None
                if key != "y":
                    msg = "cancelled"
                    continue
                if action in ("raise", "lift", "lower"):
                    ok, why = do_arms(action, cfg)
                elif action == "relax":
                    ok, why = do_relax(sides)
                else:
                    ok, why = do_open(sides, cfg) if action == "open" else do_init(sides)
                msg = why or {"relax": "shape the fingers, then s", "open": "open", "init": "homed", "raise": "to the low point", "lift": "lifting", "lower": "down to the sides"}[action]
                continue
            if key == "q":
                return
            if key == "g":
                ok, why = do_grip(sides, cfg, fraction)
                msg = why or "grip"
            elif key == "o":
                if any(r["state"] in ("holding", "moving", "fault") for r in replies):
                    confirm, msg = ("open", time.monotonic() + 5), "Let go? y = open, any other key = cancel"
                else:
                    ok, why = do_open(sides, cfg)
                    msg = why or "open"
            elif key == "i":
                confirm, msg = ("init", time.monotonic() + 5), "Homing moves the fingers; hands must be empty. y = start"
            elif key == "x":
                confirm, msg = ("relax", time.monotonic() + 5), "Motors off, the fingers go loose. y = relax"
            elif key == "s":
                ok, why = do_save(sides)
                msg = why or "grasp saved, holding it"
            elif key == "r":
                if recording():
                    termios.tcsetattr(fd, termios.TCSADRAIN, old)
                    ok, why = do_record_stop()
                    tty.setcbreak(fd)
                    msg = why or "record saved"
                else:
                    ok, why = do_record_start(cfg)
                    msg = why or "recording"
            elif key in "uld":
                action, where = {"u": ("raise", "to the low point"), "l": ("lift", "to the lift point"), "d": ("lower", "down to the sides")}[key]
                confirm, msg = (action, time.monotonic() + 5), f"The arms will go {where}, keep clear. y = start"
            elif key in "[]":
                fraction = round(min(1.3, max(0.5, fraction + (0.05 if key == "]" else -0.05))), 2)
                msg = "used at the next g"
                if replies and all(r["state"] == "holding" for r in replies):
                    ok, why = do_grip(sides, cfg, fraction, 0.5)
                    msg = why or "adjusted"
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print("Console closed, hands unchanged.")


def wait_arms(timeout=30.0):
    end = time.monotonic() + timeout
    r = ask_arms("status")
    while time.monotonic() < end and r["state"] not in ("off", "holding", "down"):
        time.sleep(0.1)
        r = ask_arms("status")
    return r


def wait_settled(sides, timeout=25.0):
    """Wait for the motion to end, so the hand is in place when the command returns."""
    end = time.monotonic() + timeout
    while time.monotonic() < end and any(r["state"] == "moving" for r in ask_all(sides, {"op": "status"})):
        time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", nargs="?", default="console",
                    choices=["start", "status", "init", "grip", "grasp", "open", "relax", "save", "raise", "lift", "lower", "stop", "record", "console", "log"])
    ap.add_argument("pose", nargs="?", help="start or stop, for record")
    ap.add_argument("name", nargs="?", default="", help="name for record start")
    ap.add_argument("--side", choices=["left", "right", "both"], default="both")
    ap.add_argument("--empty", action="store_true", help="relax from the grasp and keep its shape; only with empty hands")
    ap.add_argument("--fraction", type=float, default=1.0)
    ap.add_argument("--dry", action="store_true", help="start without hardware")
    ap.add_argument("--json", action="store_true", help="print the status as JSON")
    args = ap.parse_args()
    sides = ["left", "right"] if args.side == "both" else [args.side]
    cfg = load_config()

    if args.cmd == "console":
        return console(sides, cfg)
    if args.cmd == "log":
        for s in sides + ["arms", "record"]:
            print(f"--- {s}\n{log_tail(s)}", end="")
        return
    if args.cmd == "record":
        if args.pose not in ("start", "stop"):
            sys.exit("usage: record start [name] | record stop")
        ok, why = do_record_start(cfg, args.name, args.dry) if args.pose == "start" else do_record_stop()
        print("\n".join(describe_record()) if ok else "FAILED: " + why)
        if ok and why:
            print("WARNING: " + why)
        sys.exit(0 if ok else 1)
    ok, why = True, ""
    before = {}
    if args.cmd == "stop":
        before = {r["side"]: r["state"] for r in ask_all(sides, {"op": "status"})}
        if len(sides) == 2:
            before["arms"] = ask_arms("status")["state"]
    if args.cmd == "start":
        ok, why = do_start(sides, args.dry)
    elif args.cmd == "init":
        ok, why = do_init(sides)
    elif args.cmd in ("grip", "grasp"):
        ok, why = do_grip(sides, cfg, args.fraction)
    elif args.cmd == "relax":
        ok, why = do_relax(sides, args.empty)
    elif args.cmd == "save":
        ok, why = do_save(sides)
    elif args.cmd == "open":
        ok, why = do_open(sides, cfg)
    elif args.cmd in ("raise", "lift", "lower"):
        ok, why = do_arms(args.cmd, cfg)
        if ok:
            r = wait_arms()
            ok, why = (False, r["error"]) if r.get("error") else (True, "")
    elif args.cmd == "stop":
        ok, why = do_stop(sides)
        if ok:
            for name, state in before.items():
                print(f"{NAME.get(name, 'ARMS '):5s}  {'was not running' if state == 'down' else 'stopped'}")
            return
    if ok and args.cmd in ("init", "grip", "grasp", "open"):
        wait_settled(sides)
    replies = ask_all(sides, {"op": "status"})
    arms = ask_arms("status")
    print(json.dumps(replies + [{"side": "arms", **arms}]) if args.json else "\n".join([describe(r) for r in replies] + [describe_arms(arms, cfg)] + describe_record()))
    if why:
        print(("" if ok else "FAILED: ") + why)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
