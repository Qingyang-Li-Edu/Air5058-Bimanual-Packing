"""IK start candidates for the scripted held-item worlds of experiments/calibrate_faults.py (offline calibration only;
restored from the retired reach probe, unchanged)."""
import mujoco
import numpy as np

from control.ik import SIDES


def min_distance(ik):
    m, d = ik.model, ik.cfg.data
    best, ft = (np.inf, ""), np.zeros(6)
    for ga, gb in ik.pairs:
        for a in ga:
            for b in gb:
                dist = mujoco.mj_geomDistance(m, d, a, b, 0.05, ft)
                if dist < best[0]:
                    best = (dist, f"{m.body(m.geom_bodyid[a]).name}~{m.geom(b).name or m.body(m.geom_bodyid[b]).name}")
    return best


def margin_deg(ik):
    """Smallest distance of any arm joint to its limit (deg)."""
    m = 1e9
    for s in SIDES:
        for j in ik.jnames[s]:
            jid = ik.model.joint(j).id
            lo, hi = ik.model.jnt_range[jid]
            q = ik.cfg.q[ik.model.jnt_qposadr[jid]]
            m = min(m, q - lo, hi - q)
    return np.degrees(m)


def _solve_from(ik, targets, q0, q_home):
    ok, errs = ik.solve(targets, iters=600, q_start=q0, posture_q=q_home)
    q = ik.cfg.q.copy()
    return (not ok, min_distance(ik)[0] < 0.003, margin_deg(ik) < 15.0, float(np.linalg.norm(q - q_home))), ok, errs, q


def _distinct(cands, ik, sides, k, tol=0.6):
    """Best k candidates (sorted by cost) whose joint configurations differ by more than tol rad."""
    out = []
    for c in sorted(cands, key=lambda c: c[0]):
        qa = np.concatenate([c[3][ik.qadr[s]] for s in sides])
        if all(np.linalg.norm(qa - np.concatenate([o[3][ik.qadr[s]] for s in sides])) > tol for o in out):
            out.append(c)
        if len(out) == k:
            break
    return out


def start_candidates(ik, targets, q_home, n=16, k=4, seed=0):
    """Up to k distinct IK branches for the first pose: each arm alone from HOME and random postures (the other at
    HOME), then all combinations of the per-arm branches solved together."""
    rng = np.random.default_rng(seed)
    base = ik.cfg.q.copy()                      # keeps the gripper openings set for this pose
    for s in SIDES:
        base[ik.qadr[s]] = q_home[ik.qadr[s]]
    sides = list(targets)
    per_arm = {}
    for s in sides:
        cands = []
        for i in range(n + 1):
            q0 = base.copy()
            if i:
                for a, j in zip(ik.qadr[s], ik.jnames[s]):
                    lo, hi = ik.model.jnt_range[ik.model.joint(j).id]
                    q0[a] = rng.uniform(max(lo, -np.pi), min(hi, np.pi))
            cands.append(_solve_from(ik, {s: targets[s]}, q0, q_home))
        per_arm[s] = _distinct(cands, ik, [s], k)
    if len(sides) == 1:
        return per_arm[sides[0]]
    combos = []
    mirror = np.array([-1, 1, 1, 1, -1, -1])           # reflection y -> -y of one arm onto the other
    for a, b in ((sides[0], sides[1]), (sides[1], sides[0])):
        for ca in per_arm[a]:
            q0 = base.copy()
            q0[ik.qadr[a]] = ca[3][ik.qadr[a]]
            q0[ik.qadr[b]] = ca[3][ik.qadr[a]] * mirror
            combos.append(_solve_from(ik, targets, q0, q_home))
    for ca in per_arm[sides[0]]:
        for cb in per_arm[sides[1]]:
            q0 = base.copy()
            q0[ik.qadr[sides[0]]] = ca[3][ik.qadr[sides[0]]]
            q0[ik.qadr[sides[1]]] = cb[3][ik.qadr[sides[1]]]
            combos.append(_solve_from(ik, targets, q0, q_home))
    return _distinct(combos, ik, sides, k)


