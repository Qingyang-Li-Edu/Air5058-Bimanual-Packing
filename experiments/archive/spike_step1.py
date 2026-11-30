"""Scratch calibration of Step 1 (top-press drag) using ground truth for the item pose."""
import sys, numpy as np, mujoco
import mink
from sim.world import World
from control.arm_ctrl import ArmCtrl
from control.ik import pose
from control.trajectory import Segment, duration_for
from control.admittance import Admittance

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
w = World(seed=seed, render=False, f1=False, f2=False)
ac = ArmCtrl()
dt = 0.02
pkt = w.step(n=1)
ac.update(pkt)
for s in ("left", "right"):
    ac.grip(s, 255)
Z = np.array([0, 0, 1.0])
ep = w.ep
hx, hy, hz = w.cfg["items"][ep["size"]]["half"]
print("episode", ep)


def item_pose():
    d = w.data
    return d.body("item").xpos.copy(), d.body("item").xmat.reshape(3, 3).copy()


def run(targets_fn, T, adm=None, log=None):
    global pkt
    n = int(T / dt)
    for k in range(n):
        ac.update(pkt)
        tg = targets_fn(k * dt)
        pkt = w.step(ac.track(tg), n=10)
    return pkt


# 1. move above press points
p, R = item_pose()
off = {"left": np.array([0.0, 0.065, 0]), "right": np.array([0.0, -0.065, 0])}
yawc = R @ np.array([1, 0, 0])
def press_pts(p, R, dx=0.0):
    return {s: p + R @ (off[s] + np.array([dx, 0, 0])) for s in off}
pts = press_pts(p, R)
start = {s: ac.tcp(s) for s in off}
goal = {s: pose([pts[s][0], pts[s][1], 0.12], -Z, [1, 0, 0]) for s in off}
seg = {s: Segment(start[s], goal[s], 2.5) for s in off}
run(lambda t: {s: seg[s].at(t) for s in off}, 2.6)
print("above press pts: tcp", {s: ac.tcp(s).translation().round(3) for s in off})

# 2. descend with force regulation, then drag toward the robot (-x)
ac.tare()
Fref = float(sys.argv[2]) if len(sys.argv) > 2 else 12.0
vdrag = float(sys.argv[3]) if len(sys.argv) > 3 else 0.03
adm = {s: Admittance(D=2500.0, K=0.0, xmax=0.05) for s in off}
zc = {s: 0.12 for s in off}
state = "descend"; xoff = 0.0
for k in range(1200):
    ac.update(pkt)
    p, R = item_pose()
    tg = {}
    for s in off:
        fz = ac.env_force(s)[2]
        if state == "descend":
            zc[s] -= 0.0008
        else:
            zc[s] += -(Fref - fz) * dt / 2500.0
        tg[s] = pose([pts[s][0] + xoff, pts[s][1], zc[s]], -Z, [1, 0, 0])
    if state == "descend" and all(ac.env_force(s)[2] > 4.0 for s in off):
        state = "drag"; print("contact at k", k, {s: round(zc[s], 3) for s in off})
    if state == "drag":
        xoff -= vdrag * dt
    pkt = w.step(ac.track(tg), n=10)
    if k % 40 == 0 and state == "drag":
        p, R = item_pose()
        print(k, "Fz", {s: round(ac.env_force(s)[2], 1) for s in off}, "Fx", {s: round(ac.env_force(s)[0], 1) for s in off},
              "item", p.round(3), "yaw", round(np.degrees(np.arctan2(R[1, 0], R[0, 0])), 1), "tcp", {s: ac.tcp(s).translation().round(3).tolist() for s in off})
    if state == "drag" and p[0] - hx < 0.30 - 0.04:
        print("reached overhang at k", k, "item", p.round(3)); break

# ---------------- Step 2 calibration: pinch + pivot + lift ----------------
print("=== step 2 ===")
for s in off:
    ac.grip(s, 0)
p, R = item_pose()
yaw = np.arctan2(R[1, 0], R[0, 0])
Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
xn = lambda s_: (p + Rz @ np.array([-hx, 0, 0]))[0]
# retreat up, then go to pre-pinch
def goto(poses, T=2.0, extra=0.5):
    st = {s: ac.tcp(s) for s in poses}
    sg = {s: Segment(st[s], poses[s], T) for s in poses}
    run(lambda t: {s: sg[s].at(t) for s in poses}, T + extra)

lift = {s: pose(ac.tcp(s).translation() + np.array([0, 0, 0.08]), -Z, [1, 0, 0]) for s in off}
goto(lift, 1.0, 0.2)
Xp = Z * 0
pinch_y = {"left": 0.08, "right": -0.08}
tcp_n = {s: np.array([p[0] - hx + 0.012, p[1] + pinch_y[s], hz]) for s in off}
pre = {s: pose(tcp_n[s] + np.array([-0.045, 0, 0.0]), [1, 0, 0], Z) for s in off}
goto(pre, 2.5)
print("pre-pinch tcp", {s: ac.tcp(s).translation().round(3) for s in off})
fin = {s: pose(tcp_n[s], [1, 0, 0], Z) for s in off}
goto(fin, 1.5, 0.3)
print("at pinch tcp", {s: ac.tcp(s).translation().round(3) for s in off}, "item", item_pose()[0].round(3))
for s in off:
    ac.grip(s, 255)
for k in range(60):
    ac.update(pkt); pkt = w.step(ac.track({s: fin[s] for s in off}), n=10)
print("gripped: grip angle", {s: round(pkt.grip[s], 3) for s in off}, "Fenv", {s: ac.env_force(s).round(1).tolist() for s in off})
