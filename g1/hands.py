#!/usr/bin/env python3
"""Command line for both GMH15 hands. Runs on the G1; on the Mac use mac/hands with the same arguments.

    hands.py start [--dry]     start both controllers (connect only, no motion)
    hands.py status            show the state, no motion
    hands.py init              home and enable, fingers move; once after every hand power-up
    hands.py grip [pose]       close and keep holding; default pose is in config.json
    hands.py open              let go
    hands.py stop              with open hands: disable the motors and quit the controllers
    hands.py console           keyboard console (default)
    hands.py log               controller logs

    --side left|right          one hand only (default both: if one is not ready, neither moves)
    --fraction 0.9             how far grip closes: 1 is the pose itself, max 1.3
"""
import argparse
import json
import os
import select
import socket
import subprocess
import sys
import termios
import time
import tty
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.realpath(__file__))
RUN_DIR = os.environ.get("HANDS_RUN_DIR", os.path.join(HERE, "run"))
SDK_HOME = os.environ.get("GMH15_HOME", os.path.expanduser("~/gmh15"))
NAME = {"left": "LEFT ", "right": "RIGHT"}
STATE = {"connected": "connected, not homed", "ready": "open, ready", "moving": "moving", "holding": "HOLDING",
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
    with ThreadPoolExecutor(len(sides)) as ex:
        return list(ex.map(lambda s: ask(s, req), sides))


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


MOVABLE = ("ready", "holding", "moving")


def do_grip(sides, cfg, name=None, fraction=1.0, seconds=None):
    name = name or cfg["default_pose"]
    if name not in cfg["poses"]:
        return False, f"no pose {name}, available: {', '.join(cfg['poses'])}"
    return act(sides, {"op": "goto", "name": name, "values": cfg["poses"][name], "fraction": fraction,
                       "seconds": seconds or cfg["close_seconds"]}, MOVABLE)


def do_open(sides, cfg):
    return act(sides, {"op": "goto", "name": "open", "values": [0] * 11, "fraction": 0.0,
                       "seconds": cfg["open_seconds"]}, MOVABLE)


def do_init(sides):
    return act(sides, {"op": "init"}, ("connected", "ready"))


def do_stop(sides):
    up = [s for s in sides if ask(s, {"op": "status"})["state"] != "down"]
    return act(up, {"op": "stop"}, ("connected", "ready")) if up else (True, "was not running")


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
        lines.append("      command  " + " ".join(f"{v:5d}" for v in r["command"]))
        lines.append("      measured " + " ".join(f"{v:5d}" for v in r["joints"]))
    if r.get("temperature"):
        lines.append(f"      force(0.1N) {r['force_z']}  max {max(r['temperature']):.0f}C  motor current {r['motor_current']}")
    if r.get("hand_status") not in (None, 1) or r.get("faults"):
        lines.append(f"      hand status {r.get('hand_status')} (1 is normal)  faults {r.get('faults')}")
    for k in ("error", "read_error"):
        if r.get(k):
            lines.append(f"      ! {r[k]}")
    return "\n".join(lines)


KEYS = "g grip   o open (then y if holding)   ] tighter   [ looser   i home   q quit (hands stay as they are)"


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
            lines = ["GMH15 hands", KEYS, ""]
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
                ok, why = do_open(sides, cfg) if action == "open" else do_init(sides)
                msg = why or ("open" if action == "open" else "homed")
                continue
            if key == "q":
                return
            if key == "g":
                ok, why = do_grip(sides, cfg, None, fraction)
                msg = why or "grip"
            elif key == "o":
                if any(r["state"] in ("holding", "moving", "fault") for r in replies):
                    confirm, msg = ("open", time.monotonic() + 5), "Let go? y = open, any other key = cancel"
                else:
                    ok, why = do_open(sides, cfg)
                    msg = why or "open"
            elif key == "i":
                confirm, msg = ("init", time.monotonic() + 5), "Homing moves the fingers; hands must be empty. y = start"
            elif key in "[]":
                fraction = round(min(1.3, max(0.5, fraction + (0.05 if key == "]" else -0.05))), 2)
                msg = "used at the next g"
                if replies and all(r["state"] == "holding" for r in replies):
                    ok, why = do_grip(sides, cfg, None, fraction, 0.5)
                    msg = why or "adjusted"
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print("Console closed, hands unchanged.")


def wait_settled(sides, timeout=25.0):
    """Wait for the motion to end, so the hand is in place when the command returns."""
    end = time.monotonic() + timeout
    while time.monotonic() < end and any(r["state"] == "moving" for r in ask_all(sides, {"op": "status"})):
        time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", nargs="?", default="console",
                    choices=["start", "status", "init", "grip", "open", "stop", "console", "log"])
    ap.add_argument("pose", nargs="?", help="pose name for grip")
    ap.add_argument("--side", choices=["left", "right", "both"], default="both")
    ap.add_argument("--fraction", type=float, default=1.0)
    ap.add_argument("--dry", action="store_true", help="start without hardware")
    ap.add_argument("--json", action="store_true", help="print the status as JSON")
    args = ap.parse_args()
    sides = ["left", "right"] if args.side == "both" else [args.side]
    cfg = load_config()

    if args.cmd == "console":
        return console(sides, cfg)
    if args.cmd == "log":
        for s in sides:
            print(f"--- {s}\n{log_tail(s)}", end="")
        return
    ok, why = True, ""
    if args.cmd == "start":
        ok, why = do_start(sides, args.dry)
    elif args.cmd == "init":
        ok, why = do_init(sides)
    elif args.cmd == "grip":
        ok, why = do_grip(sides, cfg, args.pose, args.fraction)
    elif args.cmd == "open":
        ok, why = do_open(sides, cfg)
    elif args.cmd == "stop":
        ok, why = do_stop(sides)
    if ok and args.cmd in ("init", "grip", "open"):
        wait_settled(sides)
    replies = ask_all(sides, {"op": "status"})
    print(json.dumps(replies, ensure_ascii=False) if args.json else "\n".join(describe(r) for r in replies))
    if why:
        print(("" if ok else "FAILED: ") + why)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
