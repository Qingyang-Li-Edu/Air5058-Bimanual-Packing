import copy, numpy as np, mujoco, mink
from types import SimpleNamespace
from sim.scene_builder import load_cfg, HOME_Q
from control.arm_ctrl import ArmCtrl, SIDES
from control.ik import pose

Z = np.array([0, 0, 1.]); X = np.array([1, 0, 0.])
rng = np.random.default_rng(0)
for bz in (-0.2, 0.0, 0.2, 0.4):
    for bx in (-0.22, -0.32):
        cfg = copy.deepcopy(load_cfg()); cfg["arms"].update(base_x=bx, base_z=bz)
        ac = ArmCtrl(cfg, collisions=False)
        ac.pkt = SimpleNamespace(q={s: np.array(HOME_Q) for s in SIDES})
        T = pose([0.272, 0.09, 0.03], X, Z)
        sols = []
        for _ in range(40):
            seed = ac.q_full.copy()
            for a, (lo, hi) in zip(ac.qadr["left"], [(-1.5, 1.0), (-3.0, -0.3), (0.2, 3.0), (-5.0, 0.5), (-3.0, -0.2), (-5.5, 0.5)]):
                seed[a] = rng.uniform(lo, hi)
            ac.ik.set_q(seed); ok, e = ac.ik.solve({"left": T}, iters=300, q_start=seed, posture_q=seed)
            if ok:
                q = ac.ik.arm_q("left")
                # manipulability (min singular value of position Jacobian)
                J = np.zeros((6, ac.model.nv)); mujoco.mj_jacSite(ac.model, mujoco.MjData(ac.model), J[:3], J[3:], ac.model.site("left/tcp").id)
                sols.append(q)
        print(f"base_x={bx} base_z={bz}: {len(sols)} sols;", [np.round(q, 1).tolist() for q in sols[:3]], flush=True)
