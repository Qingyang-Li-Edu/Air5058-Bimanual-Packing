"""S0b: layout sweep using the controller's own planner (multi-seed + gripper flip), sequential continuation."""
import sys, copy, numpy as np
from types import SimpleNamespace
from sim.scene_builder import load_cfg, HOME_Q
from control.arm_ctrl import ArmCtrl, SIDES
from experiments.s0_spike import key_poses


def check(cfg, size, carton, verbose=False, tilt0=0.0):
    ac = ArmCtrl(cfg)
    q = {s: np.array(HOME_Q) for s in SIDES}
    ac.pkt = SimpleNamespace(q=q)
    for s in SIDES:
        for a, v in zip(ac.qadr[s], HOME_Q):
            ac.q_full[a] = v
    ac.ik.set_q(ac.q_full)
    P = key_poses(cfg, size, carton, tilt0=tilt0)
    rng = np.random.default_rng(0)
    res = {}
    for nm, T in P.items():
        sol = ac.plan_q(T, iters=400)
        if sol is None:      # extra random seeds
            for _ in range(6):
                seed = ac.q_full.copy()
                for s in SIDES:
                    for a, (lo, hi) in zip(ac.qadr[s], [(-1.5, 1), (-2.8, -0.8), (0.5, 3), (-3.5, -0.5), (-2.5, -0.7), (-5, 0)]):
                        seed[a] = rng.uniform(lo, hi)
                sol = ac.plan_q(T, iters=400, seeds=[seed], max_dist=99)
                if sol is not None:
                    break
        res[nm] = sol is not None
        if sol is not None:
            for s in sol:
                ac.pkt.q[s] = sol[s]
                for a, v in zip(ac.qadr[s], sol[s]):
                    ac.q_full[a] = v
            ac.ik.set_q(ac.q_full)
    return res


if __name__ == "__main__":
    cfg0 = load_cfg()
    grid = [(-0.22, -0.2), (-0.22, -0.15)]
    for bx, bz in grid:
        cfg = copy.deepcopy(cfg0); cfg["arms"].update(base_x=bx, base_z=bz)
        for c in "AB":
            for t0 in (20.0,):
                r = check(cfg, "M" if c == "B" else "S", c, tilt0=t0)
                print(bx, bz, c, "tilt", t0, "fails:", [k for k, v in r.items() if not v], flush=True)
