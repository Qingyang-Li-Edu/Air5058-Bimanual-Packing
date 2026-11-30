"""Reachability of the flap-folding sweeps (Step 5): for every flap of carton A / B, every arm and a few tool tilts,
can the fingertip reach the outer face at angles 90 / 60 / 30 / 0 deg (collision limits on, walls only)?

    python -u -m experiments.probe_fold
"""
import numpy as np

import experiments.probe_v2_reach as pr
from control.ik import DualArmIK, driver_for_gap, pose
from fsm.skills import FLAP_CLEAR, Flap
from sim.scene_builder import HOME_Q, build, load_cfg


def tilted(fl, a, tilt, along):
    """Like Flap.tcp but the approach axis is turned by `tilt` (rad) about the hinge axis (+: tip leads inward)."""
    n = fl.normal(a)
    k = fl.axis
    appr = -n
    appr = appr * np.cos(tilt) + np.cross(k, appr) * np.sin(tilt) + k * (k @ appr) * (1 - np.cos(tilt))
    p = fl.H + 0.8 * fl.fd * fl.direction(a) + along * k + (FLAP_CLEAR + 0.018) * n
    return pose(p, appr, k)


def main():
    cfg = load_cfg()
    model = build(cfg, robot_only=True).compile()
    ik = DualArmIK(model)
    qh = ik.cfg.q.copy()
    for s in ("left", "right"):
        qh[ik.qadr[s]] = HOME_Q
        ik.set_grip(s, driver_for_gap(0.0))
    for carton in "AB":
        ik.set_carton(carton, "majors_folded", gripper_inside=True)
        for kind, sign, along in (("minor", 1, 0.0), ("minor", -1, 0.0), ("major", 1, 0.075), ("major", -1, 0.075),
                                  ("major", 1, -0.075), ("major", -1, -0.075)):
            fl = Flap(cfg, carton, kind, sign)
            for side in ("left", "right"):
                for tilt_deg in (0, 20, -20):
                    row = []
                    for a_deg in (90, 60, 30, 0):
                        T = tilted(fl, np.radians(a_deg), np.radians(tilt_deg), along)
                        best = None
                        for c in pr.start_candidates(ik, {side: T}, qh, n=10, k=1):
                            best = c
                        row.append("OK" if best and best[1] and best[0][1] is False else f"x{best[2][side][0] * 1e3:.0f}mm" if best else "x")
                    print(f"{carton} {kind:5s} {'+' if sign > 0 else '-'} along {along:+.3f} {side:5s} tilt {tilt_deg:+3d}: {row}", flush=True)


if __name__ == "__main__":
    main()
