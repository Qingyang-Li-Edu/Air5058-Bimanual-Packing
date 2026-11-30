"""Teach the flap-folding postures (Step 5): for carton A and B and each stage (both minors, both majors with the two
arm assignments), search the tool tilt about the hinge for which the whole sweep (angle 90 -> 0 deg, both hands
together, one IK branch) is feasible, and print the starting joint configuration (taught seed) and the tilt.

    python -u -m experiments.teach_fold
"""
import numpy as np

import experiments.probe_v2_reach as pr
from control.ik import DualArmIK, driver_for_gap
from experiments.probe_fold import tilted
from fsm.skills import Flap
from sim.scene_builder import HOME_Q, build, carton_dims, load_cfg

ANGLES = (90, 75, 60, 45, 30, 15, 0)


def chain(cfg, carton, jobs, tilt):
    steps = []
    for a in ANGLES:
        tg = {sd: tilted(fl, np.radians(a), np.radians(tilt), along) for sd, (fl, along) in jobs.items()}
        steps.append((f"a={a}", tg, {"left": 0.0, "right": 0.0}))
    return steps


def main():
    cfg = load_cfg()
    ik = DualArmIK(build(cfg, robot_only=True).compile())
    qh = ik.cfg.q.copy()
    for s in ("left", "right"):
        qh[ik.qadr[s]] = HOME_Q
        ik.set_grip(s, driver_for_gap(0.0))
    print("taught_fold:")
    for carton in "AB":
        d = carton_dims(cfg, carton)
        ik.set_carton(carton, "majors_folded", gripper_inside=True)
        stages = {
            "minors": {"left": (Flap(cfg, carton, "minor", +1), 0.0), "right": (Flap(cfg, carton, "minor", -1), 0.0)},
            "majors_LF": {"left": (Flap(cfg, carton, "major", +1), d["iy"] / 4), "right": (Flap(cfg, carton, "major", -1), -d["iy"] / 4)},
            "majors_LN": {"left": (Flap(cfg, carton, "major", -1), d["iy"] / 4), "right": (Flap(cfg, carton, "major", +1), -d["iy"] / 4)},
        }
        for name, jobs in stages.items():
            for tilt in (0, 10, 20, -10, -20, 30):
                rows, q0 = pr.run_chain(ik, chain(cfg, carton, jobs, tilt), qh, False, beam=6, return_q0=True)
                nbad = sum(r[0] == "BAD" for r in rows)
                margin = min(float(r[3].split("margin")[1].split("deg")[0]) for r in rows)
                print(f"  {carton} {name:10s} tilt {tilt:+3d}: {nbad} bad, min margin {margin:5.1f}  {[r[0].strip() for r in rows]}", flush=True)
                if nbad == 0:
                    print(f"    -> seed {carton}/{name}/{tilt}: left {np.round(q0[ik.qadr['left']], 4).tolist()} right {np.round(q0[ik.qadr['right']], 4).tolist()}", flush=True)
                    break


if __name__ == "__main__":
    main()
