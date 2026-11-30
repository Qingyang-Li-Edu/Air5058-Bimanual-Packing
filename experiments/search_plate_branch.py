"""Is there ONE arm branch that carries the plate from the edge pinch, through the lift, to the vertical hang? (A branch
switch while both hands hold a rigid plate is not allowed.) Chain pinch -> lift -> pitch 30/60/90 deg with the beam
search of probe_v2_reach (no MoveJ), for a few approach yaws psi of the two grippers (fanning the hands out/in) and
pinch spacings.

    python -u -m experiments.search_plate_branch
"""
import numpy as np

import experiments.probe_v2_reach as pr
from control.ik import DualArmIK, pose
from sim.scene_builder import HOME_Q, build, load_cfg


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def plate_chain(psi_deg, gy, pin_x, P):
    """Steps of the chain for approach yaw psi (left hand turned by +psi, right by -psi about z)."""
    steps = []
    labels = [("pinch", 0, 0.0), ("lift", 0, 0.15), ("pitch 30", 30, 0.15 + 0.05), ("pitch 60", 60, 0.15 + 0.10),
              ("pitch 90", 90, 0.30)]
    for label, ang, z in labels:
        tg = {}
        for s, sg in (("left", 1), ("right", -1)):
            R = rot_y(np.radians(ang)) @ rot_z(np.radians(psi_deg) * -sg)     # psi > 0: the grippers fan in
            p = np.array([pin_x - 0.01 * ang / 90, sg * gy, (P / 2 if label == "pinch" else z)])
            tg[s] = pose(p, R @ [1.0, 0, 0], R @ [0, 0, 1.0])               # approach +x, jaws along z, then turned
        steps.append((label, tg, {"left": P, "right": P}))
    return steps


def main():
    cfg = load_cfg()
    model = build(cfg, robot_only=True).compile()
    ik = DualArmIK(model)
    qh = ik.cfg.q.copy()
    for s in ("left", "right"):
        qh[ik.qadr[s]] = HOME_Q
    P = cfg["items"]["PLATE"]["size"][2]
    ik.set_carton(None)
    pin = cfg["table"]["edge_x"] - 0.045 + 0.015
    for gy in (0.098,):
        for psi in (0, 10, 20, 30, -10, -20):
            rows = pr.run_chain(ik, plate_chain(psi, gy, pin, P), qh, False, beam=8)
            print(f"psi {psi:4d}  gy {gy}: {[r[0].strip() for r in rows]}  last: {rows[-1][2]} {rows[-1][3]}", flush=True)


if __name__ == "__main__":
    main()
