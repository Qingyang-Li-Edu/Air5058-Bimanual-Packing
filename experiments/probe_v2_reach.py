"""Phase 1 gate: kinematic feasibility of the v1.0 cell (PLAN_v1.md section 7, gate 1.2).

For every key pose of the six steps (both products) solve the dual-arm IK on the robot-only model with all collision
limits on, warm-started along each step's chain of poses, and report per pose: convergence, TCP error, smallest
joint-limit margin, smallest singular value of each active arm's TCP Jacobian (near 0 = near a singularity),
smallest collision distance and the largest joint jump from the previous pose of the chain (a jump means the
warm-started solution switched branch, i.e. the chain is not one smooth motion).

    python -m experiments.probe_v2_reach
"""
import mink
import mujoco
import numpy as np

from control.ik import ARM_JOINTS, SIDES, DualArmIK, driver_for_gap, pose
from sim.scene_builder import HOME_Q, build, carton_dims, load_cfg, web_pose

DOWN, X, Y, Z = (0, 0, -1), (1, 0, 0), (0, 1, 0), (0, 0, 1)


def chains(cfg):
    L, items = cfg["line"], cfg["items"]
    xc, yn, yp = L["x"], L["nest_y"], L["pre_y"]
    A, B = carton_dims(cfg, "A"), carton_dims(cfg, "B")
    floor = L["z"] + A["t"]                                   # carton inner floor
    T = cfg["cushions"]["thickness"]
    plate = items["PLATE"]["size"]
    edge = cfg["table"]["edge_x"] - 0.04                      # plate's near edge after slide-to-edge (4 cm overhang)
    pin = edge + 0.015                                        # pad centre 1.5 cm inside the plate
    gy = 0.098                                                # pinch points either side of the plate centre
    top_ins = floor + 0.005 + plate[0] - 0.012                # TCP when the plate stands in the bottom slot
    vx = 0.44                                                 # vase on the stopped infeed
    neck = 0.125                                              # neck TCP above the vase foot
    brace = items["VASE"]["belly_r"] + 0.013
    v_floor = floor + 0.01                                    # vase foot in the bottom cushion recess
    tipsB = L["z"] + B["ztop"] + B["t"] + B["fd"] * np.sin(np.radians(cfg["cartons"]["holder_deg"]))
    tipsA = L["z"] + A["ztop"] + A["t"] + A["fd"] * np.sin(np.radians(cfg["cartons"]["holder_deg"]))
    flap_top = L["z"] + A["closed_top"]

    def placed(c, role, z_bottom, y):
        p, cl = web_pose(cfg, c, role, origin=(xc, y, z_bottom), yaw=0.0)
        return [p[0], p[1], p[2] - cfg["cushions"]["web"]["depth"] / 2], DOWN, cl

    def above(pl):
        return [pl[0][0], pl[0][1], 0.25], pl[1], pl[2]

    def web(c, role):
        p, cl = web_pose(cfg, c, role)
        return [p[0], p[1], p[2] - cfg["cushions"]["web"]["depth"] / 2], cl

    out = {}
    P, V, W = plate[2], 2 * items["VASE"]["neck_r"], 2 * cfg["cushions"]["web"]["half"]     # gaps when closed on them
    def both(g):
        return {"left": g, "right": g}

    def pinch(yc):
        return {s: pose([pin, sg * gy, plate[2] / 2], X, Z) for s, sg in (("left", 1), ("right", -1))}
    out["PLATE step2 pinch+lift+pitch (carton waiting at the pre-station)"] = ("A", "open", yp, [
        ("pinch", pinch(0), both(P)),
        ("lift", {s: pose([pin, sg * gy, 0.15], X, Z) for s, sg in (("left", 1), ("right", -1))}, both(P)),
        *[(f"pitch {a} deg", {s: pose([pin - 0.01 * a / 90, sg * gy, 0.15 + 0.15 * a / 90],
                                       [np.cos(np.radians(a)), 0, -np.sin(np.radians(a))],
                                       [np.sin(np.radians(a)), 0, np.cos(np.radians(a))])
                                  for s, sg in (("left", 1), ("right", -1))}, both(P)) for a in (30, 60, 90)],
    ])
    out["PLATE step3 insert in A (carton at station)"] = ("A", "open", yn, [
        ("over A (foot clears flap tips)", {s: pose([xc, yn + sg * gy, tipsA + 0.015 + plate[0] - 0.012], DOWN, X)
                                            for s, sg in (("left", 1), ("right", -1))}, both(P)),
        ("in slot", {s: pose([xc, yn + sg * gy, top_ins], DOWN, X) for s, sg in (("left", 1), ("right", -1))},
         both(P)),
        ("released", {s: pose([xc, yn + sg * gy, top_ins], DOWN, X) for s, sg in (("left", 1), ("right", -1))},
         both(P + 0.012)),
    ])
    out["VASE step2-3 (neck pinch + belly brace, lift, insert in B)"] = ("B", "open", yn, [
        ("grasp", {"left": pose([vx, 0, neck], DOWN, X), "right": pose([vx, -brace, 0.06], Y, Z)},
         {"left": V, "right": 0.0}),
        ("lift", {"left": pose([vx, 0, neck + 0.10], DOWN, X), "right": pose([vx, -brace, 0.16], Y, Z)},
         {"left": V, "right": 0.0}),
        ("over B (foot clears flap tips)", {"left": pose([xc, yn, tipsB + 0.015 + neck], DOWN, X),
                                            "right": pose([xc, yn - brace, tipsB + 0.015 + 0.06], Y, Z)},
         {"left": V, "right": 0.0}),
        ("brace off (foot 2 cm above rim)", {"left": pose([xc, yn, L["z"] + B["ztop"] + 0.02 + neck], DOWN, X),
                                             "right": pose([xc, yn - 0.16, 0.20], Y, Z)}, {"left": V, "right": 0.0}),
        ("in recess", {"left": pose([xc, yn, v_floor + neck], DOWN, X)}, {"left": V}),
        ("released", {"left": pose([xc, yn, v_floor + neck], DOWN, X)}, {"left": V + 0.012}),
    ])
    for c in "AB":
        p, cl = web(c, "bottom")
        out[f"step1 bottom cushion {c} (right arm, carton at the pre-station)"] = (c, "open", yp, [
            ("pick", {"right": pose(p, DOWN, cl)}, {"right": W}),
            ("lift", {"right": pose([p[0], p[1], 0.25], DOWN, cl)}, {"right": W}),
            ("above carton", {"right": pose(*above(placed(c, "bottom", floor, yp)))}, {"right": W}),
            ("place", {"right": pose(*placed(c, "bottom", floor, yp))}, {"right": W}),
            ("released", {"right": pose(*placed(c, "bottom", floor, yp))}, {"right": W + 0.015}),
        ])
        p, cl = web(c, "top")
        top_bottom = (floor + 0.005 + plate[0] - (T - 0.005) if c == "A" else
                      v_floor + items["VASE"]["belly_z"][0] + 0.086)
        out[f"step4 top cushion {c} (left arm, carton at the station)"] = (c, "open", yn, [
            ("pick", {"left": pose(p, DOWN, cl)}, {"left": W}),
            ("lift", {"left": pose([p[0], p[1], 0.25], DOWN, cl)}, {"left": W}),
            ("above carton", {"left": pose(*above(placed(c, "top", top_bottom, yn)))}, {"left": W}),
            ("place", {"left": pose(*placed(c, "top", top_bottom, yn))}, {"left": W}),
            ("released", {"left": pose(*placed(c, "top", top_bottom, yn))}, {"left": W + 0.015}),
        ])
        d = carton_dims(cfg, c)
        y_rel = d["iy"] / 2 + d["t"]
        y_c1 = cfg["line"]["rail_y"][0] + 0.03 - y_rel        # carton centre when its front is 3 cm under the rails
        y_lift = L["rail_y"][0] - L["rail_lead"] - 0.03       # front press point 3 cm before the lead-in
        def press(yc, sg, d=d):
            return pose([xc, yc + sg * d["iy"] / 4, flap_top + 0.022], DOWN, X)
        out[f"step6 carton {c} seam press-and-follow (left front quarter, right rear quarter)"] = (
            c, "majors_folded", yn, [
                ("start", {"left": press(yn, 1), "right": press(yn, -1)}, both(0.0)),
                ("left lifts off", {"left": pose([0.05, 0.30, 0.25], DOWN, X),
                                    "right": press(y_lift - d["iy"] / 4, -1)}, both(0.0)),
                ("right releases (front 3 cm under the rails)", {"right": press(y_c1, -1)}, both(0.0))])
    return out


def sigma_min(ik, side):
    m, d = ik.model, ik.cfg.data
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    mujoco.mj_jacSite(m, d, jp, jr, m.site(f"{side}/tcp").id)
    cols = [m.joint(f"{side}/{j}").dofadr[0] for j in ARM_JOINTS]
    return float(np.linalg.svd(np.vstack([jp[:, cols], jr[:, cols]]), compute_uv=False).min())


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


def _solve_from(ik, targets, q0, q_home):
    ok, errs = ik.solve(targets, iters=600, q_start=q0, posture_q=q_home)
    q = ik.cfg.q.copy()
    return (not ok, min_distance(ik)[0] < 0.003, ik.margin_deg() < 15.0, float(np.linalg.norm(q - q_home))), ok, errs, q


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


FLIP = mink.SE3.from_rotation(mink.SO3.from_z_radians(np.pi))


def _chain_cost(b):
    rows = b[0]
    near_limit = sum(float(r[3].split("margin")[1].split("deg")[0]) < 15.0 for r in rows)
    return (sum(r[0] == "BAD" for r in rows), near_limit, b[2])


def movej_clear(ik, q_a, q_b, n=40):
    """Joint-space straight-line move q_a -> q_b: smallest collision distance and joint-limit margin along it."""
    dmin, margin = np.inf, np.inf
    for t in np.linspace(0, 1, n):
        ik.cfg.update(q_a + (q_b - q_a) * t)
        dmin, margin = min(dmin, min_distance(ik)[0]), min(margin, ik.margin_deg())
    return dmin, margin


def run_chain(ik, steps, q_home, flip, beam=4, switch=(), return_q0=False):
    """Beam search along a chain of poses: every surviving branch is warm-started into the next pose; branches are
    ranked by (infeasible poses so far, poses within 15 deg of a joint limit, accumulated joint motion). Returns the report rows of the best branch."""
    def prepare(k):
        label, targets, grips = steps[k]
        targets = {s: (T @ FLIP if flip else T) for s, T in targets.items()}
        for s in SIDES:
            ik.set_grip(s, driver_for_gap(grips[s]) if s in grips else 0.0)
        return label, targets

    def report(label, targets, ok, errs, q, q_prev):
        jump = max(np.degrees(np.abs(q[ik.qadr[s]] - q_prev[ik.qadr[s]]).max()) for s in targets)
        dist, where = min_distance(ik)
        sig = {s: sigma_min(ik, s) for s in targets}
        flag = "OK " if ok and dist > 0.003 else "BAD"
        e = " ".join(f"{s[0]}:{errs[s][0] * 1e3:4.1f}mm/{errs[s][1]:4.1f}deg" for s in targets)
        return (flag, f"{label:34s}", e, f" margin {ik.margin_deg():5.1f}deg ",
                f"sigma_min {' '.join(f'{s[0]}:{v:.3f}' for s, v in sig.items())} ",
                f"jump {jump:5.1f}deg  dmin {dist * 1e3:5.1f}mm ({where})")

    label, targets = prepare(0)
    beams = []
    for c in start_candidates(ik, targets, q_home, k=beam):
        ik.cfg.update(c[3])
        beams.append(([report(label, targets, c[1], c[2], c[3], q_home)], c[3], 0.0, c[3]))
    for k in range(1, len(steps)):
        label, targets = prepare(k)
        nxt = []
        for rows, q_prev, travel, q_first in beams:
            q0 = ik.cfg.q.copy()
            for s in SIDES:
                q0[ik.qadr[s]] = q_prev[ik.qadr[s]]
            ok, errs = ik.solve(targets, iters=600, q_start=q0, posture_q=q_home)
            q = ik.cfg.q.copy()
            row = report(label, targets, ok, errs, q, q_prev)
            nxt.append((rows + [row], q, travel + float(np.linalg.norm(q - q_prev)), q_first))
            if label in switch:                      # other IK branches, found from the chain's last pose, reached by MoveJ
                _, fin_targets = prepare(len(steps) - 1)
                cands = start_candidates(ik, fin_targets, q_home, k=6)
                prepare(k)
                for c in cands:
                    ok_b, errs_b = ik.solve(targets, iters=600, q_start=c[3], posture_q=q_home)
                    q_b = ik.cfg.q.copy()
                    dmin, margin = movej_clear(ik, q_prev, q_b)
                    ik.cfg.update(q_b)
                    row = report(label + f" [MoveJ branch: path dmin {dmin * 1e3:.0f}mm]", targets,
                                 ok_b and dmin > 0.003, errs_b, q_b, q_prev)
                    nxt.append((rows + [row], q_b, travel + 10.0, q_first))
        beams = []
        for switched in (False, True):               # the best `beam` branches of each family (with / without MoveJ)
            beams += sorted([b for b in nxt if any("MoveJ" in r[1] for r in b[0]) == switched],
                            key=_chain_cost)[:beam]
    best = min(beams, key=_chain_cost)
    return (best[0], best[3]) if return_q0 else best[0]


def main():
    cfg = load_cfg()
    model = build(cfg, robot_only=True).compile()
    ik = DualArmIK(model)
    q_home = ik.cfg.q.copy()
    for s in SIDES:
        q_home[ik.qadr[s]] = HOME_Q
    bad = 0
    ko0 = {g: model.geom_pos[g].copy() for g in range(model.ngeom) if model.geom(g).name.startswith("keepout")}
    for name, (carton, state, carton_y, steps) in chains(cfg).items():
        for g, p in ko0.items():                      # carton keep-outs where the carton stands in this chain
            model.geom_pos[g] = p + [0, carton_y - cfg["line"]["nest_y"], 0]
        ik.set_carton(carton, state, gripper_inside=state == "majors_folded", y=carton_y)
        best = None
        for flip in (False, True):                    # the 2F-85 is symmetric: try the grasp turned by 180 deg
            rows = run_chain(ik, steps, q_home, flip, switch=("lift",))
            nbad = sum(r[0] == "BAD" for r in rows)
            if best is None or nbad < best[0]:
                best = (nbad, flip, rows)
        print(f"\n== {name}{'  [grasps turned 180 deg]' if best[1] else ''}")
        for r in best[2]:
            print("  " + " ".join(r))
        bad += best[0]
    print(f"\n{bad} pose(s) not feasible")


if __name__ == "__main__":
    main()
