#!/usr/bin/env python3
"""Arm controller against a simulated robot (armd --dry). Runs both groups at once, about 60 s."""
import json, os, socket, subprocess, sys, tempfile, time

G1 = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
failed = 0
if len(sys.argv) < 2:
    groups = [subprocess.Popen([sys.executable, __file__, g]) for g in ("motion", "stop")]
    sys.exit(any([g.wait() for g in groups]))
D = tempfile.mkdtemp()
P = json.load(open(G1 + "/config.json"))["arm_path"]
path = f"{len(P)} " + " ".join(str(x) for r in P for x in r)
def ask(line):
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(2); s.connect(D + "/arms.sock"); s.sendall((line + "\n").encode()); b = b""
        while not b.endswith(b"\n"): b += s.recv(9999)
    return json.loads(b)
def start(): 
    p = subprocess.Popen([G1 + "/build/armd", D, "--dry"], stdout=open(D + "/log", "a"), stderr=subprocess.STDOUT); time.sleep(.3); return p
def world(fsm=501, **load): open(D + "/arms.dry", "w").write(f"{fsm} " + " ".join(str(load.get(f"j{i}", 0)) for i in range(14)))
def until(states, t=30):
    e = time.time() + t; big = 0; last = ask("status")
    while time.time() < e:
        r = ask("status"); big = max(big, max(abs(a - b) for a, b in zip(r["target"], last["target"]))); last = r
        if r["state"] in states: return r, big
        time.sleep(.02)
    raise SystemExit(f"timeout in {r['state']}")
def ok(n, c, i=""):
    global failed
    failed += not c
    print("ok   " if c else "FAIL ", n, "" if c else i)
p = start(); near = lambda a, b: max(abs(x - y) for x, y in zip(a, b)) < .02; M = [1,-1,-1,1,-1,1,-1]; F = P[-1] + [m * x for m, x in zip(M, P[-1])]
if sys.argv[1] == "motion":
    ok("idle", ask("status")["state"] == "off"); world(1); time.sleep(.1); r = ask("raise " + path); ok("refused outside walking mode", not r["ok"], r); world(); time.sleep(.1)
    ok("bad input refused", not any(ask(x)["ok"] for x in ("raise", "raise 1 1 2", "raise 1 9 0 0 0 0 0 0", "raise 1 nan 0 0 0 0 0 0", "goto", "raise 99")))
    t = time.time(); ok("raise", ask("raise " + path)["ok"]); r, big = until(["holding"]); ok(f"reached, mirrored ({time.time()-t:.1f} s, largest step {big:.3f} rad)", near(r["target"], F) and r["weight"] == 1 and big < .05, r)
    ok("quit refused while up", not ask("quit")["ok"]); os.kill(p.pid, 9); p.wait(); time.sleep(.2)
    p = start(); world(); ask("raise " + path); time.sleep(2.5); r, _ = until(["holding"]); ok("restart and raise again", near(r["target"], F))
    top = json.load(open(G1 + "/config.json"))["arm_lift"]; path4 = f"{len(P) + 1} " + " ".join(str(x) for r in P + [top] for x in r)
    t = time.time(); ask("raise " + path4); r, big = until(["holding"])
    ok(f"lift straight from the low point ({time.time()-t:.1f} s, largest step {big:.3f})", near(r["target"][:7], top) and big < .05 and time.time() - t < 6, r)
    ask("raise " + path); r, _ = until(["holding"]); ok("back to the low point", near(r["target"], F), r); ask("raise " + path4); until(["holding"])
    t = time.time(); ask("lower " + path4); r, big = until(["off"]); ok(f"lowered ({time.time()-t:.1f} s, largest step {big:.3f})", r["weight"] == 0 and near(r["q"], [.3,.25,0,.97,.15,0,0,.3,-.25,0,.97,-.15,0,0]) and big < .05, r)
    ask("raise " + path); time.sleep(4.5); world(j3=20); r, _ = until(["holding"]); ok("blocked: stops", "in the way" in r["error"] and not near(r["target"], F), r); world(); ask("raise " + path); time.sleep(.1); r, _ = until(["holding"]); ok("continues after that", near(r["target"], F), r)
    world(1); time.sleep(.2); r = ask("status"); ok("damping by remote: lets go at once", r["state"] == "off" and "walking mode" in r["error"], r); world(); time.sleep(.3); ok("does not come back by itself", ask("status")["state"] == "off")
    ask("raise " + path); time.sleep(3.5); p.terminate(); t = time.time(); p.wait(25); ok(f"kill: lowers first, then exits ({time.time()-t:.1f} s)", time.time() - t > 2)
else:
    def put(name, text): open(f"{D}/arms.dry.{name}", "w").write(text)
    def up():
        put("keys", "0"); put("trouble", ""); time.sleep(.1); r = ask("raise " + path); assert r["ok"], r; time.sleep(2.6)
    def click(k): put("keys", str(k)); time.sleep(.08); put("keys", "0"); time.sleep(.08)
    R1, L1, START, SELECT, R2, L2, B, X, Y = 1, 2, 4, 8, 16, 32, 512, 1024, 2048
    for name, k, limit in (("L2+B", L2 | B, .1), ("L2+Y", L2 | Y, .1), ("R1+Y", R1 | Y, .8), ("R2+Y", R2 | Y, .8), ("SELECT+X", SELECT | X, .8)):
        up(); t = time.time(); put("keys", str(k)); r, _ = until(["off"]); dt = time.time() - t
        ok(f"{name}: lets go in {dt:.2f} s", dt < limit and r["weight"] == 0, r); put("keys", "0"); time.sleep(.2)
        ok(f"{name}: stays off", ask("status")["state"] == "off")
    up(); click(Y); time.sleep(1); click(Y)
    for k in (START, L1, L2): click(k); click(k)
    ok("single clicks, START and speed keys: arms stay", ask("status")["state"] in ("raising", "holding"), ask("status"))
    time.sleep(1); click(Y); click(Y); time.sleep(.7); r = ask("status"); ok("double click Y: lets go", r["state"] == "off" and "gesture" in r["error"], r)
    for what, word in (("foreign", "another program"), ("shake", "shakes")):
        up(); put("trouble", what); r, _ = until(["off"], 3); ok(f"{what}: lets go", word in r["error"], r)
    up(); world(-1); r, _ = until(["off"], 3); ok("mode unreadable: lets go", "cannot read" in r["error"], r); world()
    put("trouble", ""); put("keys", str(L2)); time.sleep(.1); ok("raise refused while a key is pressed", not ask("raise " + path)["ok"])
    rows = [x.split(",") for x in open(D + "/arms.csv")]; ok("record has the L2+B press", any(x[4] == "0220" for x in rows), len(rows))
    p.kill()
print(sys.argv[1] + (": all passed" if not failed else f": {failed} failed"))
sys.exit(bool(failed))
