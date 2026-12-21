#!/usr/bin/env python3
"""Arm controller against a simulated robot (armd --dry). About 60 s."""
import json, os, socket, subprocess, sys, tempfile, time

G1 = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
failed = 0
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
ok("idle", ask("status")["state"] == "off"); world(1); time.sleep(.1); r = ask("raise " + path); ok("refused outside walking mode", not r["ok"], r); world(); time.sleep(.1)
ok("bad input refused", not any(ask(x)["ok"] for x in ("raise", "raise 1 1 2", "raise 1 9 0 0 0 0 0 0", "raise 1 nan 0 0 0 0 0 0", "goto", "raise 99")))
t = time.time(); ok("raise", ask("raise " + path)["ok"]); r, big = until(["holding"]); ok(f"reached, mirrored ({time.time()-t:.1f} s, largest step {big:.3f} rad)", near(r["target"], F) and r["weight"] == 1 and big < .05, r)
ok("quit refused while up", not ask("quit")["ok"]); os.kill(p.pid, 9); p.wait(); time.sleep(.2)
p = start(); world(); ask("raise " + path); time.sleep(2.5); r, _ = until(["holding"]); ok("restart and raise again", near(r["target"], F))
t = time.time(); ask("lower " + path); r, big = until(["off"]); ok(f"lowered ({time.time()-t:.1f} s, largest step {big:.3f})", r["weight"] == 0 and near(r["q"], [.3,.25,0,.97,.15,0,0,.3,-.25,0,.97,-.15,0,0]) and big < .05, r)
ask("raise " + path); time.sleep(4.5); world(j3=20); r, _ = until(["holding"]); ok("blocked: stops", "in the way" in r["error"] and not near(r["target"], F), r); world(); ask("raise " + path); time.sleep(.1); r, _ = until(["holding"]); ok("continues after that", near(r["target"], F), r)
world(1); time.sleep(.2); r = ask("status"); ok("damping by remote: lets go at once", r["state"] == "off" and "walking mode" in r["error"], r); world(); time.sleep(.3); ok("does not come back by itself", ask("status")["state"] == "off")
ask("raise " + path); time.sleep(3.5); p.terminate(); t = time.time(); p.wait(25); ok(f"kill: lowers first, then exits ({time.time()-t:.1f} s)", time.time() - t > 2)
print("all passed" if not failed else f"{failed} failed")
sys.exit(bool(failed))
