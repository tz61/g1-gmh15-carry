"""Replay a record in MuJoCo: the G1 with both GMH15 hands, moved by the recorded joint angles. Run by mac/record replay.

    replay.py records/NAME                window; space pause, left/right 5 s back/forward, up/down speed
    replay.py records/NAME --video        writes NAME/replay.mp4

The pose is what the sensors measured; nothing is simulated. The feet are put on the floor, the place is the robot's own
odometry. Finger tips turn from gray to red with the measured force (full red at 10 N). What the robot carried was not
recorded and is not shown. How the hands sit on the wrists is taken from photos, to within a centimetre or two.
"""
import argparse
import csv
import math
import os
import time

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
G1 = os.environ.get("G1_MODEL", os.path.expanduser("~/g1-hardware/third_party/ScaleBFM/ScaleBridge/scalebridge/data/robot/g1_29dof/g1_29dof.xml"))
HAND = os.path.join(HERE, "..", "models", "hand", "DexH15_{0}_urdf")
FINGERS = ("index", "middle", "ring", "pinky")
HZ = 50
FULL_FORCE = 10.0


def hand_spec(side):
    folder = HAND.format(side)
    with open(f"{folder}/urdf/DexH15_{side}_urdf.urdf") as f:
        text = f.read()
    text = text.replace(f"package://DexH15_{side}_urdf/meshes/", "")
    i = text.index("<robot")
    j = text.index(">", i) + 1
    text = text[:j] + f'<mujoco><compiler meshdir="{os.path.abspath(folder)}/meshes" discardvisual="false" fusestatic="false" balanceinertia="true"/></mujoco>' + text[j:]
    return mujoco.MjSpec.from_string(text)


def build():
    spec = mujoco.MjSpec.from_file(G1)
    for side in ("left", "right"):
        for g in list(spec.geoms):
            if g.meshname == f"{side}_rubber_hand":
                spec.delete(g)
        # Hand: fingers -z, thumb side +x. Wrist: forearm +x, thumb side +z. The palm starts 5 cm from its origin and
        # 3.5 cm off to one side; put it against the end of the wrist, in line with the forearm, as on the robot.
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]], float).flatten())
        frame = spec.body(f"{side}_wrist_yaw_link").add_frame(pos=[-0.006, 0.035 if side == "left" else -0.035, 0], quat=q)
        hand = hand_spec(side)
        frame.attach_body(hand.body(f"{side}_palm_link"), "", "")
    if not any(g.type == mujoco.mjtGeom.mjGEOM_PLANE for g in spec.geoms):
        tex = spec.add_texture(name="floor", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER, rgb1=[.86, .86, .84], rgb2=[.78, .78, .76], width=300, height=300)
        mat = spec.add_material(name="floor", texrepeat=[2, 2], texuniform=True)
        mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "floor"
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, .05], material="floor")
        spec.worldbody.add_light(pos=[0, 0, 4], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 720
    return spec.compile()


def read(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def hand_angles(row):
    """15 joint angles from the 11 recorded values (0-1000); the last finger joint is coupled to the middle one."""
    v = lambda k: float(row["q_" + k]) if row["q_" + k] else 0.0
    out = []
    for f in FINGERS:
        first, second = v(f + "_1") * 80 / 1000, v(f + "_2") * 80 / 1000
        out += [first, second, second * 1.3265 / 1.4242]
    return [math.radians(a) for a in out + [(v("thumb_swing") + 500) * 109.6 / 1000, v("thumb_1") * 87 / 1000, v("thumb_2") * 120.1 / 1000]]


class Replay:
    def __init__(self, folder):
        self.m = build()
        self.d = mujoco.MjData(self.m)
        rows = [r for r in read(os.path.join(folder, "robot.csv")) if float(r["torso_qw"]) != 0 or float(r["torso_qx"]) != 0]
        self.t = np.array([float(r["mono"]) for r in rows])
        self.start, self.t = self.t[0], self.t - self.t[0]
        self.adr = lambda j: self.m.jnt_qposadr[self.m.joint(j).id]
        names = [k[:-6] for k in rows[0] if k.endswith("_cmd_q")]
        full = lambda n: {"l_": "left_", "r_": "right_"}.get(n[:2], n[:2]) + n[2:] + "_joint"
        self.body = [self.adr(full(n)) for n in names]
        self.q = np.array([[float(r[n + "_q"]) for n in names] for r in rows])
        self.base = np.array([[float(r[k]) for k in ("odom_x", "odom_y", "pelvis_qw", "pelvis_qx", "pelvis_qy", "pelvis_qz")] for r in rows])
        self.base[:, :2] -= self.base[0, :2]
        self.hands = {}
        for side in ("left", "right"):
            path = os.path.join(folder, side + "_hand.csv")
            if not os.path.exists(path):
                continue
            h = read(path)
            joints = [f"{side}_{f}_joint_{i}" for f in FINGERS + ("thumb",) for i in range(3)]
            tips = [[g for g in range(self.m.ngeom) if self.m.body(self.m.geom_bodyid[g]).name.startswith((f"{side}_{f}_link_2", f"{side}_{f}_tactile"))] for f in FINGERS + ("thumb",)]
            force = np.array([[math.sqrt(sum(float(r[f"force_{f}_{c}"]) ** 2 for c in "xyz")) * 0.1 for f in FINGERS + ("thumb",)] for r in h])
            self.hands[side] = (np.array([float(r["mono"]) for r in h]) - self.start, [self.adr(j) for j in joints], np.array([hand_angles(r) for r in h]), tips, force)
        self.m.geom_matid[[g for h in self.hands.values() for tip in h[3] for g in tip]] = -1
        self.feet = [g for g in range(self.m.ngeom) if "ankle_roll" in self.m.body(self.m.geom_bodyid[g]).name]
        self.end = self.t[-1]

    def lowest(self):
        low = 9.0
        for g in self.feet:
            if self.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                mesh = self.m.geom_dataid[g]
                a, n = self.m.mesh_vertadr[mesh], self.m.mesh_vertnum[mesh]
                low = min(low, (self.d.geom_xpos[g][2] + self.m.mesh_vert[a:a + n] @ self.d.geom_xmat[g].reshape(3, 3)[2]).min())
            else:
                low = min(low, self.d.geom_xpos[g][2] - self.m.geom_size[g][0])
        return low

    def show(self, t):
        i = min(np.searchsorted(self.t, t), len(self.t) - 1)
        q = self.d.qpos
        q[:2], q[2], q[3:7] = self.base[i, :2], 0.8, self.base[i, 2:]
        q[self.body] = self.q[i]
        for times, adr, angles, tips, force in self.hands.values():
            k = min(np.searchsorted(times, t), len(times) - 1)
            q[adr] = angles[k]
            for tip, f in zip(tips, force[k]):
                x = min(1.0, f / FULL_FORCE) ** 0.6
                self.m.geom_rgba[tip] = [.62 + .3 * x, .62 * (1 - .75 * x), .62 * (1 - .8 * x), 1]
        mujoco.mj_kinematics(self.m, self.d)
        q[2] -= self.lowest()
        mujoco.mj_forward(self.m, self.d)

    def camera(self, cam):
        cam.type, cam.distance, cam.azimuth, cam.elevation = mujoco.mjtCamera.mjCAMERA_FREE, 2.3, 150, -14
        self.follow(cam)

    def follow(self, cam):
        cam.lookat[:] = [self.d.qpos[0], self.d.qpos[1], 0.75]


def window(r):
    import mujoco.viewer
    s = {"t": 0.0, "run": True, "speed": 1.0}

    def key(k):
        if k == 32:
            s["run"] = not s["run"]
        elif k in (262, 263):
            s["t"] = min(max(s["t"] + (5 if k == 262 else -5), 0), r.end)
        elif k in (264, 265):
            s["speed"] = min(max(s["speed"] * (2 if k == 265 else .5), .125), 8)
    r.show(0)
    with mujoco.viewer.launch_passive(r.m, r.d, key_callback=key, show_left_ui=False, show_right_ui=False) as v:
        r.camera(v.cam)
        last = time.monotonic()
        while v.is_running():
            now = time.monotonic()
            if s["run"]:
                s["t"] += (now - last) * s["speed"]
                if s["t"] > r.end:
                    s["t"] = 0.0
            last, before = now, r.d.qpos[:2].copy()
            with v.lock():
                r.show(s["t"])
                v.cam.lookat[:2] += r.d.qpos[:2] - before     # follow the robot, keep the user's view angle
            v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT, f"{s['t']:.1f} / {r.end:.0f} s   x{s['speed']:g}", "space: pause   left/right: 5 s   up/down: speed"))
            v.sync()
            time.sleep(max(0, 1 / HZ - (time.monotonic() - now)))


def video(r, out, fps=30, start=0.0, end=None):
    import imageio
    cam = mujoco.MjvCamera()
    r.show(start)
    r.camera(cam)
    with mujoco.Renderer(r.m, 720, 1280) as ren, imageio.get_writer(out, fps=fps, macro_block_size=8, quality=8) as w:
        for t in np.arange(start, end or r.end, 1 / fps):
            r.show(t)
            r.follow(cam)
            ren.update_scene(r.d, cam)
            w.append_data(ren.render())
    print(out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("--video", action="store_true")
    a = ap.parse_args()
    replay = Replay(a.folder)
    video(replay, os.path.join(a.folder, "replay.mp4")) if a.video else window(replay)
