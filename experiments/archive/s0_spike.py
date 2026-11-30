"""S0 feasibility spike: IK reachability of all key TCP poses for a layout."""
import sys, copy
import numpy as np
import mujoco
from sim.scene_builder import load_cfg, build, HOME_Q
from control.ik import DualArmIK, pose, ARM_JOINTS

X = np.array([1, 0, 0.]); Y = np.array([0, 1, 0.]); Z = np.array([0, 0, 1.])


def home_q(model):
    d = mujoco.MjData(model)
    for s in ("left", "right"):
        for j, q in zip(ARM_JOINTS, HOME_Q):
            d.joint(f"{s}/{j}").qpos = q
    mujoco.mj_forward(model, d)
    return d.qpos.copy()


def key_poses(cfg, size="M", carton="B", yaw=0.0, tilt0=0.0):
    hx, hy, hz = cfg["items"][size]["half"]
    ex = cfg["table"]["edge_x"]
    xc = np.mean(cfg["infeed"]["x"])
    P = {}
    ly = 0.09
    for nm, x in (("press_start", xc), ("press_end", ex - 0.04 + hx)):
        P[nm] = {"left": pose([x, +ly, 2 * hz + 0.012], -Z, X), "right": pose([x, -ly, 2 * hz + 0.012], -Z, X)}
    xf = ex - 0.04 + 2 * hx
    L = 2 * hx
    for th in (0, 30, 60, 90):
        t = np.radians(th)
        n = np.array([np.sin(t), 0, np.cos(t)]); app = np.array([np.cos(t), 0, -np.sin(t)])
        if tilt0:   # gripper pitched down by tilt0 relative to the item
            tt = np.radians(th + tilt0); app = np.array([np.cos(tt), 0, -np.sin(tt)]); n = np.array([np.sin(tt), 0, np.cos(tt)])
        d = np.array([-np.cos(t), 0, np.sin(t)])
        pos = np.array([xf, 0, 0]) + d * (L - 0.012) + n * hz * 0
        pos = pos + n * hz
        P[f"pivot{th}"] = {"left": pose(pos + [0, 0.09, 0], app, n), "right": pose(pos + [0, -0.09, 0], app, n)}
    P["hang_lift"] = {s: pose([xf, sy * 0.09, 2 * hx + 0.06], -Z, X) for s, sy in (("left", 1), ("right", -1))}
    cc = cfg["cartons"][carton]["center"]
    cl = cfg["cartons"]["clearance"]
    cz = cfg["conveyor"]["z"] + 0.002
    depth = 2 * hz + 0.042
    ix, iy = 2 * hx + cl, 2 * hy + cl
    # 3 tilt-in over the well carton (tilt toward the robot, pivot on the far wall)
    xp = cc[0] + ix / 2 - 0.02
    for th in (90, 70, 50):
        t = np.radians(th)
        n = np.array([-np.sin(t), 0, np.cos(t)]) * 1
        d = np.array([-np.cos(t), 0, np.sin(t)])
        pos = np.array([xp, 0, cz + 0.012]) + d * (2 * hx - 0.012) + n * hz
        P[f"tiltB{th}"] = {s: pose(pos + [0, cc[1] + sy * 0.09, 0], -d, n) for s, sy in (("left", 1), ("right", -1))}
    near = "left" if cc[1] > 0 else "right"
    far = "right" if near == "left" else "left"
    sg = 1 if cc[1] > 0 else -1
    px, py = cfg["pad_dispenser"]
    P["pad_pick"] = {near: pose([px, sg * py, 0.03], -Z, X)}
    P["pad_place"] = {near: pose([cc[0], cc[1], cz + 2 * hz + 0.06], -Z, Y)}
    P["minor_fold"] = {"left": pose([cc[0], cc[1] + iy / 2 + 0.03, cz + depth + 0.10], -Z, X),
                       "right": pose([cc[0], cc[1] - iy / 2 - 0.03, cz + depth + 0.10], -Z, X)}
    P["major_near"] = {near: pose([cc[0] - ix / 4, cc[1], cz + depth + 0.06], -Z, X)}
    P["major_far"] = {near: pose([cc[0] + ix / 4, cc[1], cz + depth + 0.06], -Z, X)}
    # 6 lateral push toward the outbound lane: far arm pushes the inner end wall, near arm holds the seam
    for nm, dy in (("push0", 0.0), ("push1", sg * 0.30)):
        yw = cc[1] - sg * (iy / 2 + 0.004) + dy
        P[nm] = {near: pose([cc[0], cc[1] + dy, cz + depth + 0.03], -Z, Y),
                 far: pose([cc[0], yw - sg * 0.03, cz + depth - 0.03], -Z, X)}
    return P


def run(cfg, size="M", carton="B", verbose=True):
    spec = build(cfg, robot_only=True)
    model = spec.compile()
    ik = DualArmIK(model)
    q0 = home_q(model)
    ik.set_q(q0)
    P = key_poses(cfg, size, carton)
    res = {}
    q = q0
    qprev = q0
    for name, T in P.items():
        ik.set_q(q0)
        ok, errs = ik.solve(T, iters=600, q_start=q0, posture_q=q0)
        if not ok:   # retry continuing from the previous solution
            ok, errs = ik.solve(T, iters=600, q_start=qprev, posture_q=q0)
        qprev = ik.cfg.q.copy()
        mg = ik.margin_deg()
        res[name] = (ok, mg, {s: (round(e[0] * 1000, 1), round(e[1], 1)) for s, e in errs.items()})
        if verbose:
            print(f"{name:12s} ok={ok!s:5s} margin={mg:6.1f}deg err(mm,deg)={res[name][2]}")
    return res


if __name__ == "__main__":
    cfg = load_cfg()
    run(cfg, sys.argv[1] if len(sys.argv) > 1 else "M", sys.argv[2] if len(sys.argv) > 2 else "B")
