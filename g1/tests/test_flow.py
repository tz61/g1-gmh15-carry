#!/usr/bin/env python3
"""Full flow in dry-run mode: no hands, no robot, no serial ports. About 70 s."""
import json
import os
import pty
import signal
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
RUN = tempfile.mkdtemp(prefix="hands_test_")
EXTRA = {"HANDS_RUN_DIR": RUN, "HANDS_RECORD_DIR": RUN + "/records", "HANDS_GRASP_FILE": RUN + "/grasp.json"}
ENV = {**os.environ, **EXTRA}
sys.path.insert(0, ROOT)
os.environ.update(EXTRA)
import hands  # noqa: E402
import handd  # noqa: E402

CFG = hands.load_config()
OPEN = [round(v) for v in handd.OPEN_MOTORS]
GRASP = {"left": [4000, 4100, 4200, 4300, 6000, 2000, 900], "right": [3900, 4000, 4100, 4200, 6100, 2100, 800]}
TABLE = GRASP["left"]
BOTH = ["left", "right"]
failed = 0


def check(name, cond, info=""):
    global failed
    failed += not cond
    print(("ok    " if cond else "FAIL  ") + name + ("" if cond else f"   {info}"), flush=True)


def run(*args):
    r = subprocess.run([sys.executable, os.path.join(ROOT, "hands.py"), *args], env=ENV, capture_output=True, text=True)
    return r.returncode, r.stdout + r.stderr


def st(side="left"):
    return hands.ask(side, {"op": "status"})


def wait(fn, timeout=6.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if fn():
            return True
        time.sleep(0.05)
    return False


def touch(name):
    open(os.path.join(RUN, name), "w").close()


try:
    check("status says not running before start", "not running" in run("status")[1])
    code, out = run("start", "--dry")
    check("start", code == 0 and st()["state"] == st("right")["state"] == "connected", out)
    check("start does not enable the motors", not json.load(open(f"{RUN}/left.dry.json"))[1] if os.path.exists(f"{RUN}/left.dry.json") else True)
    code, out = run("grip")
    check("grip refused before homing", code == 1 and "not homed" in out and st()["state"] == "connected", out)

    check("home the left hand only", run("init", "--side", "left")[0] == 0 and st()["state"] == "ready")
    check("grip refused without a saved grasp", "No grasp saved" in run("grip")[1])
    code, out = run("relax")
    check("one hand not ready: neither relaxes", code == 1 and st()["state"] == "ready", out)
    check("home the right hand", run("init", "--side", "right")[0] == 0 and st("right")["command"] == OPEN)

    code, out = run("relax")
    check("relax: motors off, still homed", code == 0 and all(st(s)["state"] == "relaxed" for s in BOTH) and not json.load(open(f"{RUN}/left.dry.json"))[1], out)
    for s in BOTH:
        json.dump(GRASP[s], open(f"{RUN}/{s}.shape", "w"))
    code, out = run("save")
    saved = json.load(open(RUN + "/grasp.json"))
    check("save: each hand its own grasp, held without moving", code == 0 and all(saved[s]["motors"] == GRASP[s] == st(s)["command"]
          and st(s)["state"] == "holding" for s in BOTH), out)
    for s in BOTH:
        os.remove(f"{RUN}/{s}.shape")
    check("relax refused while closed", run("relax")[0] == 1 and st()["state"] == "holding")
    check("open again", run("open")[0] == 0 and all(st(s)["command"] == OPEN and st(s)["state"] == "ready" for s in BOTH))
    check("relax, then open without saving", run("relax")[0] == 0 and run("open")[0] == 0 and st()["state"] == "ready")

    code, out = run("grip")
    check("both hands reach their grasp", code == 0 and all(st(s)["command"] == GRASP[s] and st(s)["state"] == "holding" for s in BOTH), out)
    code, out = run("init")
    check("homing refused while closed", code == 1 and st()["command"] == TABLE, out)
    check("stop refused while closed, arm controller included", run("stop")[0] == 1 and st()["state"] == "holding"
          and hands.ask_arms("status")["state"] == "off")
    check("also refused when sent straight to the controller", not hands.ask("left", {"op": "init"})["ok"] and not hands.ask("left", {"op": "stop"})["ok"])
    bad = [{"op": "goto", "motors": [1] * 3, "seconds": 1}, {"op": "goto", "motors": [float("nan")] * 7, "seconds": 1},
           {"op": "goto", "motors": TABLE, "seconds": 0}, {"op": "goto", "motors": TABLE, "fraction": 9, "seconds": 1}, {"op": "x"}]
    check("invalid commands refused, no motion", not any(hands.ask("left", b)["ok"] for b in bad) and st()["command"] == TABLE)

    touch("left.break")
    check("loose cable: left hand reports a fault", wait(lambda: st()["state"] == "fault"), st())
    check("right hand not affected", st("right")["state"] == "holding" and st("right")["command"] == GRASP["right"])
    check("open with one faulty hand: neither moves", run("open")[0] == 1 and st("right")["command"] == GRASP["right"])
    os.remove(f"{RUN}/left.break")
    check("cable back: recovers by itself, same pose", wait(lambda: st()["state"] == "holding") and st()["command"] == TABLE, st())

    def crash():      # holding something: measured angles are smaller than the command
        os.kill(st()["pid"], signal.SIGKILL)
        time.sleep(0.2)
        json.dump([[v * 0.7 for v in TABLE], True], open(f"{RUN}/left.dry.json", "w"))

    old = st()["pid"]
    crash()
    check("controller killed and restarted: same command, same grip", run("start", "--dry")[0] == 0 and st()["state"] == "holding"
          and st()["command"] == TABLE and st()["pose"] == "grasp" and st()["pid"] != old, st())
    crash()
    touch("left.nodata")
    check("restart without position readings does not let go", run("start", "--dry")[0] == 0 and st()["command"] == TABLE, st())
    crash()
    last = open(f"{RUN}/left.last.json").read()
    os.remove(f"{RUN}/left.last.json")
    code, out = run("start", "--dry")
    check("nothing known about the pose: refuses to take over", code == 1 and "not taking over" in out
          and json.load(open(f"{RUN}/left.dry.json"))[0][0] == TABLE[0] * 0.7, out)
    open(f"{RUN}/left.last.json", "w").write(last)
    os.remove(f"{RUN}/left.nodata")
    run("start", "--dry")

    touch("left.break")
    wait(lambda: st()["state"] == "fault")
    json.dump([[0] * 7, False], open(f"{RUN}/left.dry.json", "w"))
    os.remove(f"{RUN}/left.break")
    check("hand lost power: asks for homing", wait(lambda: st()["state"] == "connected") and "init" in st()["error"], st())
    check("grip works again after homing", run("init", "--side", "left")[0] == 0 and run("grip", "--fraction", "0.8")[0] == 0
          and st()["command"][0] == round(TABLE[0] * 0.8), st())
    touch("right.break")
    run("open", "--side", "right")
    os.remove(f"{RUN}/right.break")
    wait(lambda: st("right")["state"] == "holding")

    # console, driven through a pseudo-terminal
    master, slave = pty.openpty()
    import fcntl, struct, termios
    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", 30, 120, 0, 0))
    con = subprocess.Popen([sys.executable, os.path.join(ROOT, "hands.py")], env=ENV, stdin=slave, stdout=slave, stderr=slave,
                           start_new_session=True)
    os.close(slave)

    def key(k, pause=0.5):
        os.write(master, k.encode())
        time.sleep(pause)
        import select
        while select.select([master], [], [], 0)[0]:
            os.read(master, 65536)

    time.sleep(0.8)
    key("o"); key("x")
    check("console: o then another key does not let go", st()["state"] == "holding" and st()["fraction"] == 0.8, st())
    key("]", 1.2)
    check("console: ] closes 5% more", abs(st()["fraction"] - 0.85) < 1e-6 and st("right")["fraction"] == st()["fraction"], st())
    os.close(master)      # same as losing the network
    con.wait(timeout=5)
    check("hands keep holding after the console is cut off", st()["state"] == st("right")["state"] == "holding", st())

    code, out = run("record", "start", "test-1", "--dry")
    check("record starts", code == 0 and "REC" in out and "WARNING" not in out, out)
    check("no second record, no bad name", run("record", "start", "--dry")[0] == 1 and hands.do_record_start(CFG, "../x", True)[0] is False)
    code, out = run("lift")
    check("lift refused from the sides", code == 1 and hands.ask_arms("status")["state"] == "off", out)
    code, out = run("raise")
    check("arms go up while the hands hold", code == 0 and hands.ask_arms("status")["state"] == "holding", out)
    check("raise stops at the low point", "LOW POINT" in out, out)
    code, out = run("lift")
    check("lift with closed hands", code == 0 and "LIFTED" in out and hands.ask_arms("status")["target"][:7] == CFG["arm_lift"], out)
    code, out = run("raise")
    check("raise goes back down to the low point", code == 0 and "LOW POINT" in out, out)
    run("lift")
    code, out = run("lower")
    check("arms refuse to go down while the hands are closed", code == 1 and hands.ask_arms("status")["state"] == "holding", out)
    check("open", run("open")[0] == 0 and all(st(s)["command"] == OPEN and st(s)["state"] == "ready" for s in BOTH))
    run("relax")
    touch("left.nodata")
    check("connection lost while relaxed: noticed, asks for homing", wait(lambda: st()["state"] == "connected" and st()["error"], 8), st())
    os.remove(f"{RUN}/left.nodata")
    touch("left.homefail")
    code, out = run("init", "--side", "left")
    check("failed homing is reported", code == 1 and "homing failed" in out and st()["state"] == "connected", out)
    touch("left.zero")
    check("no homing needed while the zero is valid", run("init", "--side", "left")[0] == 0 and st()["state"] == "ready")
    os.remove(f"{RUN}/left.homefail")
    os.remove(f"{RUN}/left.zero")
    seen = (([0, 8, 33, 43, 2981, 1522, 48], [18, 0, 2, 0, 8, 0, 0, 28, -189, 173, 4], True), ([794, 1074, 1304, 1135, 3775, 2879, 7481], [192, 0, 201, 0, 238, 0, 220, 0, -116, 317, 674], True),
            ([0, 0, 0, 0, 5019, 0, 0], [2, 0, 0, 0, 0, 0, 0, 0, -1, 0, 0], True), ([0] * 7, [14, 0, 0, 0, 8, 0, 9, 0, -500, 0, 0], True), ([0] * 7, [424, 0, 422, 0, 348, 0, 323, 0, -500, 0, 0], False),
            ([0] * 7, [191, 0, 178, 0, 156, 0, 132, 0, -500, 0, 0], False), ([3333, 479, 34, 43, 2941, 1309, 47], [49, 865, 87, 3, 19, 0, 0, 28, -192, 149, 4], True))
    check("zero check against readings of the real hands", all(handd.zero_fits(m, j) == want for m, j, want in seen), [handd.zero_fits(m, j) for m, j, _ in seen])
    check("homing after that", run("init")[0] == 0)
    check("stop refused while the arms are up", run("stop")[0] == 1 and st()["state"] == "ready")
    check("stop refused while recording", "record" in run("stop")[1] and st()["state"] == "ready")
    code, out = run("record", "stop")
    check("record stops, right rates printed", out.count(" 30 per second") == 2 and " 100 per second" in out and code == 0 and "REC" not in run("status")[1], out)
    import csv
    folder = hands.REC_DIR + "/" + open(RUN + "/last_record").read().strip()
    meta = json.load(open(folder + "/meta.json"))
    for name, hz, columns in (("robot", 100, 11 + 28 + 11 + 29 * 12), ("left_hand", 30, 7 + 11 + 28 + 5 + 15 + 981), ("right_hand", 30, 7 + 11 + 28 + 5 + 15 + 981)):
        rows = list(csv.reader(open(f"{folder}/{name}.csv")))
        times = [float(r[1]) for r in rows[1:]]
        rate = (len(times) - 1) / (times[-1] - times[0])
        check(f"{name}.csv: {columns} columns, {rate:.0f} per second", all(len(r) == columns for r in rows) and len(set(rows[0])) == columns
              and abs(rate - hz) < 0.1 * hz and meta["rows"][name] == len(times), (len(rows), len(rows[0]), rate, meta["rows"]))
    rows = list(csv.DictReader(open(folder + "/left_hand.csv")))
    check("the record has the hand opening", {r["state"] for r in rows} >= {"holding", "moving", "ready"} and float(rows[0]["motor1_pos"]) > 3000 > 1 > float(rows[-1]["motor1_pos"]))
    code, out = run("lower")
    check("arms go down", code == 0 and hands.ask_arms("status")["state"] == "off", out)
    touch("left.zero")
    run("stop", "--side", "left")
    json.dump(GRASP["left"], open(f"{RUN}/left.shape", "w"))
    run("start", "--side", "left", "--dry")
    check("start with a valid zero: relaxed, the shape is kept and can be saved", st()["state"] == "relaxed" and run("save", "--side", "left")[0] == 0
          and st()["command"] == GRASP["left"], st())
    os.remove(f"{RUN}/left.shape")
    os.remove(f"{RUN}/left.zero")
    run("open", "--side", "left")
    code, out = run("stop")
    check("stop says what it stopped", out.count("stopped") == 3, out)
    check("a second stop says nothing was running", run("stop")[1].count("was not running") == 3)
    check("stop works when open, motors off", code == 0 and not json.load(open(f"{RUN}/left.dry.json"))[1]
          and all(st(s)["state"] == "down" for s in BOTH), out)
finally:
    for pid in [st(s).get("pid") for s in BOTH] + [hands.ask_arms("status").get("pid")]:
        if pid:
            os.kill(pid, signal.SIGKILL)
print("\nall passed" if not failed else f"\n{failed} failed")
sys.exit(bool(failed))
