"""Phase 1 calibration of the two runtime faults (PLAN.md section 5).

    python -m experiments.calibrate_faults f2     F2 (GigE packet loss): how far does a damaged frame pull a naive
                                                  foreground-blob position estimate?
    python -m experiments.calibrate_faults f1     F1 (forearm bump): what does a bump of a given force do to a held item?

F2 is judged on the real estimator (perception/estimator.py): the robust one (integrity check + gate + Kalman
filter) against the raw one (nofilter ablation), fed with the same faulty frames of a product standing on the stopped
infeed belt.
"""
import json
import sys

import mujoco
import numpy as np

from sim.scene_builder import load_cfg
from sim.world import World


def f2_run(seed, cfg, seconds=40.0):
    """One stopped-belt run with the F2 chain active (the real fault model, in the world), the robust estimator and
    the raw one (nofilter) fed with the same packets. Returns per-frame position errors in mm and the kind votes."""
    from perception.estimator import ProductEstimator
    w = World(cfg, seed=seed, f1=False, f2=True)
    bg = w.commissioning_frame()
    est = {"robust": ProductEstimator(cfg, bg), "raw": ProductEstimator(cfg, bg, robust=False)}
    errs = {k: [] for k in est}
    kinds = {k: [] for k in est}
    frames = 0
    for _ in range(int(seconds / 0.02)):
        pkt = w.step()
        for e in est.values():
            e.update(pkt)
        if pkt.overhead is not None:
            frames += 1
            p = w.data.body("item").xpos
            for k, e in est.items():
                if e.initialised:
                    errs[k].append(float(np.hypot(e.x[0] - p[0], e.x[1] - p[1]) * 1e3))
                    kinds[k].append(e.kind)
    n_loss = sum(1 for ev in w.faults.events if ev[1] == "F2_loss")
    n_drop = sum(1 for ev in w.faults.events if ev[1] == "F2_drop")
    kind = w.kind
    w.close()
    return kind, errs, kinds, frames, n_loss, n_drop


def f2():
    cfg = load_cfg()
    f2c = cfg["faults"]["f2"]
    res = {"PLATE": {"robust": [], "raw": []}, "VASE": {"robust": [], "raw": []}}
    wrong = {"robust": 0, "raw": 0}
    tot = dict(frames=0, loss=0, drop=0)
    for seed in range(int(sys.argv[2]) if len(sys.argv) > 2 else 16):
        kind, errs, kinds, frames, n_loss, n_drop = f2_run(seed, cfg)
        for k in errs:
            res[kind][k] += errs[k]
            wrong[k] += sum(x != kind for x in kinds[k][10:])
        tot["frames"] += frames
        tot["loss"] += n_loss
        tot["drop"] += n_drop
    print(f"F2 GigE faults on the stopped belt, packet_px={f2c['packet_px']}, packets {f2c['n_lost']}, "
          f"p_drop={f2c['p_drop']}: {tot['frames']} frames delivered, {tot['loss']} damaged, {tot['drop']} dropped")
    print("position error of the estimate [mm]; robust = integrity check + gate + KF, raw = nofilter")
    print(f"{'item':6s} {'estimator':9s} {'n':>6s} {'>5mm':>6s} {'>10mm':>6s} {'>20mm':>6s} {'max':>7s} {'median':>7s}")
    summary = {}
    for kind, d in res.items():
        for k, e in d.items():
            e = np.array(e)
            if not len(e):
                continue
            summary[f"{kind}/{k}"] = dict(n=len(e), gt5=float((e > 5).mean()), gt10=float((e > 10).mean()),
                                         gt20=float((e > 20).mean()), max=float(e.max()))
            print(f"{kind:6s} {k:9s} {len(e):6d} {(e > 5).mean():6.3f} {(e > 10).mean():6.3f} {(e > 20).mean():6.3f} "
                  f"{e.max():7.1f} {np.median(e):7.2f}")
    print(f"frames with a wrong or undecided kind vote after the first 10 frames: robust {wrong['robust']}, raw {wrong['raw']}")
    json.dump(summary, open("out/v1.5/calibrate_f2.json", "w"), indent=1)


def held_world(kind, seed=3, grip=255.0, force=None):
    """World with the product held in the air by the grippers, the way Step 2 carries it (scripted, joint space):
    PLATE pinched by both hands at the bench edge and lifted 15 cm; VASE neck-pinched by the left hand with the right
    hand's closed fingertips against the belly, lifted 10 cm. Returns (world, snapshot after settling)."""
    from control.ik import DualArmIK, driver_for_gap, pose
    from experiments.ik_start import start_candidates
    from fsm.skills import DOWN, X, Y, Z
    from sim.scene_builder import HOME_Q, build
    from sim.uncertainty import sample_episode
    cfg = load_cfg()
    ep = sample_episode(cfg, np.random.default_rng(seed))
    ep.update(kind=kind, mass=float(np.mean(cfg["items"][kind]["mass"])), com=[0.01, 0.0])
    w = World(cfg, seed=seed, f1=False, f2=False, episode=ep, render=False)
    w.belts["infeed"] = False
    ik = DualArmIK(build(cfg, robot_only=True).compile())
    qh = ik.cfg.q.copy()
    for s in ("left", "right"):
        qh[ik.qadr[s]] = HOME_Q
    d, m = w.data, w.model
    P, items = cfg["items"]["PLATE"]["size"], cfg["items"]
    j = m.joint("item_free")
    if kind == "PLATE":
        edge = cfg["table"]["edge_x"] - 0.04
        pin, gy = edge + 0.015, 0.09
        d.qpos[j.qposadr[0]:j.qposadr[0] + 7] = [edge + P[0] / 2, 0.0, P[2] / 2 + 0.001, 1, 0, 0, 0]
        poses = [{s: pose([pin, sg * gy, P[2] / 2], X, Z) for s, sg in (("left", 1), ("right", -1))},
                 {s: pose([pin, sg * gy, 0.15], X, Z) for s, sg in (("left", 1), ("right", -1))}]
        grips = {"left": P[2], "right": P[2]}
    else:
        vx, neck, brace = 0.44, 0.125, items["VASE"]["belly_r"] + 0.013
        d.qpos[j.qposadr[0]:j.qposadr[0] + 7] = [vx, 0.0, 0.001, 1, 0, 0, 0]
        poses = [{"left": pose([vx, 0, neck], DOWN, X), "right": pose([vx, -brace, 0.06], Y, Z)},
                 {"left": pose([vx, 0, neck + 0.10], DOWN, X), "right": pose([vx, -brace, 0.16], Y, Z)}]
        grips = {"left": 2 * items["VASE"]["neck_r"], "right": 0.0}
    for s in ("left", "right"):
        ik.set_grip(s, driver_for_gap(grips[s]))
    cand = start_candidates(ik, poses[0], qh, k=1)[0]
    assert cand[1], f"{kind}: grasp pose not reachable"
    q0 = {s: cand[3][ik.qadr[s]].copy() for s in ("left", "right")}
    ik.solve(poses[1], q_start=cand[3], posture_q=qh)
    q1 = {s: ik.cfg.q[ik.qadr[s]].copy() for s in ("left", "right")}
    from sim.world import ARM_J
    for s in ("left", "right"):
        for jn, q in zip(ARM_J, q0[s]):
            d.joint(f"{s}/{jn}").qpos = q
    mujoco.mj_forward(m, d)
    cmd = dict(q={s: q0[s].copy() for s in q0}, grip={"left": 0.0, "right": 0.0}, station={})
    if force is not None:
        cmd["grip_force"] = {"left": force, "right": force}
    for _ in range(25):
        w.step(cmd)
    cmd["grip"] = {"left": grip, "right": grip}
    for _ in range(100):                                    # close (the vase brace hand closes on nothing)
        w.step(cmd)
    for k in range(1, 101):                                 # lift over 2 s
        cmd["q"] = {s: q0[s] + (q1[s] - q0[s]) * k / 100 for s in q0}
        w.step(cmd)
    for _ in range(50):
        w.step(cmd)
    return w, w.get_state()


def f1():
    cfg = load_cfg()
    f1c = cfg["faults"]["f1"]
    rng = np.random.default_rng(1)
    forces = tuple(int(x) for x in sys.argv[2].split(",")) if len(sys.argv) > 2 else (40, 80, 120)
    grips = tuple(float(x) for x in sys.argv[3].split(",")) if len(sys.argv) > 3 else (120.0, 255.0)   # gripper command (squeeze)
    summary = {}
    print("F1: forearm bump on a held item. 4 directions x 2 arms per cell, duration 0.2 s")
    print(f"{'item':6s} {'grip':>5s} {'force':>6s} {'trk err[deg]':>13s} {'tcp push[mm]':>13s} {'slip>5mm/tilt>10':>17s} {'dropped':>8s} {'peak g':>7s}")
    for kind, grip in [(k, g) for k in ("PLATE", "VASE") for g in grips]:
        w, snap = held_world(kind, grip=grip)
        item_bid = w.item_bid
        p_ref = w.data.xpos[item_bid].copy()
        z_ref = float(p_ref[2])
        if z_ref < 0.05:
            print(f"{kind:6s} {grip:5.0f}  NOT HELD in the baseline (z={z_ref:.3f})")
            continue
        for F in forces:
            rows = []
            for side in ("left", "right"):
                for k in range(4):
                    w.set_state(snap)
                    fm = w.faults
                    fm.enable_f1, fm.f1_state, fm.f1_by_hold = True, "armed", False
                    fm.f1_at, fm.f1_dur, fm.f1_side = w.data.time + 0.1, 0.2, side
                    phi = 2 * np.pi * k / 4 + rng.uniform(0, 0.3)
                    fm.f1_force = F * np.array([np.cos(phi), np.sin(phi), 0.0])
                    w.item_force_peak = 0.0
                    R0 = w.data.xmat[item_bid].reshape(3, 3).copy()
                    tcp0 = w.data.site_xpos[w.model.site(f"{side}/tcp").id].copy()
                    err = push = 0.0
                    for _ in range(150):
                        pkt = w.step()
                        err = max(err, float(np.abs(pkt.q[side] - w.cmd["q"][side]).max()))
                        push = max(push, float(np.linalg.norm(w.data.site_xpos[w.model.site(f"{side}/tcp").id] - tcp0)))
                    R1 = w.data.xmat[item_bid].reshape(3, 3)
                    tilt = float(np.degrees(np.arccos(np.clip((R0.T @ R1)[2, 2], -1, 1))))
                    slip = float(np.linalg.norm(w.data.xpos[item_bid] - p_ref)) * 1e3
                    dropped = w.data.xpos[item_bid][2] < z_ref - 0.04
                    rows.append((np.degrees(err), push * 1e3, slip > 5 or tilt > 10, dropped,
                                 w.item_force_peak / (w.ep["mass"] * 9.81)))
            a = np.array(rows, float)
            summary[f"{kind}/{grip:.0f}/{F}"] = dict(err_deg=float(a[:, 0].mean()), push_mm=float(a[:, 1].mean()),
                                         slipped=float(a[:, 2].mean()), dropped=float(a[:, 3].mean()),
                                         peak_g=float(a[:, 4].max()))
            print(f"{kind:6s} {grip:5.0f} {F:5d}N {a[:, 0].mean():13.2f} {a[:, 1].mean():13.1f} {a[:, 2].mean():17.2f} "
                  f"{a[:, 3].mean():8.2f} {a[:, 4].max():7.1f}")
        w.close()
    print(f"configured: force {f1c['force']} N, duration {f1c['duration']} s")
    json.dump(summary, open("out/v1.5/calibrate_f1.json", "w"), indent=1)


def main():
    {"f2": f2, "f1": f1}[sys.argv[1] if len(sys.argv) > 1 else "f2"]()


if __name__ == "__main__":
    main()
