"""Teach the branch-critical two-arm postures of the cell program (plate pinch, plate hang, vase grasp): joint
configurations found by multi-start IK on the robot-only model for the nominal geometry. The skills use them as IK seeds,
i.e. as taught points. Prints the YAML block for config.yaml.

    python -m experiments.teach_plate
"""
import numpy as np

import experiments.probe_v2_reach as pr
import experiments.search_plate_branch as sp
from control.ik import DualArmIK, driver_for_gap, pose
from sim.scene_builder import HOME_Q, build, load_cfg


def chain_ok(ik, steps, q_start, q_home):
    """Warm-start the chain pose by pose from q_start: all poses must converge, collision free, 15 deg off the limits."""
    q = q_start
    for _label, tg, grips in steps:
        for s, g in grips.items():
            ik.set_grip(s, driver_for_gap(g))
        ok, _ = ik.solve(tg, iters=600, q_start=q, posture_q=q_home)
        q = ik.cfg.q.copy()
        if not ok or pr.min_distance(ik)[0] < 0.003 or ik.margin_deg() < 15.0:
            return False
    return True


def main():
    cfg = load_cfg()
    ik = DualArmIK(build(cfg, robot_only=True).compile())
    ik.set_carton(None)
    qh = ik.cfg.q.copy()
    for s in ("left", "right"):
        qh[ik.qadr[s]] = HOME_Q
    P = cfg["items"]["PLATE"]["size"][2]
    pin = cfg["table"]["edge_x"] - 0.045 + 0.015
    psi = 20.0
    steps = sp.plate_chain(psi, 0.098, pin, P)
    print("taught:")
    print("  plate_pinch:           # chain pinch -> lift -> vertical hang on ONE branch, approach yaw psi = %g deg" % psi)
    for ik_grips in [steps[0][2]]:
        for s, g in ik_grips.items():
            ik.set_grip(s, driver_for_gap(g))
    for c in pr.start_candidates(ik, steps[0][1], qh, n=40, k=8):
        if c[1] and chain_ok(ik, steps, c[3], qh):
            for s in ("left", "right"):
                print(f"    {s}: {np.round(c[3][ik.qadr[s]], 4).tolist()}")
            break
    else:
        print("    NO CHAIN FOUND")
    vx, V = 0.44, 2 * cfg["items"]["VASE"]["neck_r"]
    brace = cfg["items"]["VASE"]["belly_r"] + 0.013
    tg = {"left": pose([vx, 0.0, 0.125], (0, 0, -1), (1, 0, 0)), "right": pose([vx, -brace, 0.06], (0, 1, 0), (0, 0, 1))}
    for s, g in zip(("left", "right"), (V, 0.0)):
        ik.set_grip(s, driver_for_gap(g))
    best = None
    for c in pr.start_candidates(ik, tg, qh, n=40, k=6):
        if c[1] and (best is None or c[0][2:] < best[0]):
            best = (c[0][2:], c[3])
    print("  vase_grasp:")
    for s in ("left", "right"):
        print(f"    {s}: {np.round(best[1][ik.qadr[s]], 4).tolist()}")


if __name__ == "__main__":
    main()
