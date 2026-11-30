"""Debug one seed: run Steps 1-4 with the controller log plus ground-truth item / flap state at key events.

    python -m experiments.dev_run 120              # batch-identical start-up
    python -m experiments.dev_run 120 --item       # also trace the item pose during the tilt-in
    python -m experiments.dev_run 120 --trace      # report the first contact of every body with a carton
    python -m experiments.dev_run 120 --save       # pickle the world state after Step 4

Ground truth is printed for diagnosis only; the controller never sees it.
"""
import argparse
import pickle

import numpy as np

from eval import ground_truth as gt
from fsm.context import Ctx, drive
from fsm.pipeline import monitor as task_monitor
from fsm.pipeline import pick_and_pack
from perception.estimator import ItemEstimator
from sim.scene_builder import load_cfg
from sim.world import World

GT_EVENTS = ("tilt plan", "tilted", "released", "item seen flat", "item not flat -> topple push", "after topple",
             "item settled", "pad gripped", "pad placed")


def flap_angles(w, carton):
    d = w.data
    deg = lambda j: round(float(np.degrees(d.joint(j).qpos[0])), 1)  # noqa: E731
    return dict(minors=[deg(f"carton{carton}_minorj{s}") for s in (-1, 1)],
                majors=[deg(f"carton{carton}_majorj{s}") for s in (-1, 1)])


def print_gt(w, tag):
    carton = "A" if w.ep["size"] == "S" else "B"
    p, R = gt.item_pose(w)
    print(f"   FLAPS[{tag}]", flap_angles(w, carton))
    print(f"   GT[{tag}] item", p.round(3), "normal", (R @ [0, 0, 1]).round(2), "xaxis", (R @ [1, 0, 0]).round(2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("seed", type=int)
    ap.add_argument("--item", action="store_true")
    ap.add_argument("--trace", action="store_true")
    ap.add_argument("--save", action="store_true")
    ap.add_argument("--f1", action="store_true")
    ap.add_argument("--f2", action="store_true")
    ap.add_argument("--no-recovery", action="store_true", help="faults on, monitors and recovery off (ablation)")
    ap.add_argument("--f1-at", type=float, default=None, help="force the F1 onset to this many seconds into the hold")
    ap.add_argument("--f1-anywhere", action="store_true", help="F1 hold time also counts over the well (failure-case run)")
    ap.add_argument("--f1-repeat", type=int, default=0, help="re-arm F1 this many more times (failure case: retry cap)")
    ap.add_argument("--f1-side", default=None, choices=["left", "right", "both"])
    ap.add_argument("--blackout", type=float, nargs=2, metavar=("T0", "T1"), help="camera completely down between these sim times (needs --f2)")
    ap.add_argument("--max-sim", type=float, default=None, help="stop after this much simulated time (s)")
    ap.add_argument("--hold-trace", action="count", default=0, help="every 0.5 s: jaw gaps, F/T load, ground-truth item pose")
    ap.add_argument("--until", type=int, default=6, help="stop the pipeline after this step (4 for a Step-4 snapshot)")
    a = ap.parse_args()

    cfg = load_cfg()
    w = World(cfg, seed=a.seed, f1=a.f1, f2=a.f2, render=True)
    est = ItemEstimator(cfg)
    ctx = Ctx(cfg, est=est)
    last = {"img": None}
    seen, tick = set(), [0]
    base_update, base_log = ctx.update, ctx.log

    def update(pkt):
        if pkt.overhead is not None:
            last["img"] = pkt.overhead
        base_update(pkt)
        tick[0] += 1
        if a.hold_trace and tick[0] % (5 if a.hold_trace == 2 else 25) == 0 and ctx.step_name != "INIT":
            p_, _ = gt.item_pose(w)
            gp = {s_: round(float(est.gripper_gap(ctx.pkt.grip[s_])) * 1000, 1) for s_ in ("left", "right")}
            fz = {s_: round(float(ctx.ac.env_force(s_)[2]), 1) for s_ in ("left", "right")}
            print(f"   HT t={ctx.t:6.1f} {ctx.step_name:20s} gap mm {gp} env Fz {fz} item {p_.round(3)} est {est.item.pos.round(3)} init {est.initialised} faults {len(w.faults.events)}")
        if a.item and ctx.step_name == "STEP3_TILT_IN" and tick[0] % 25 == 0:
            p, R = gt.item_pose(w)
            fz = sum(ctx.ac.env_force(s)[2] for s in ("left", "right"))
            print("   IT", round(w.data.time, 1), "item", p.round(3), "n", (R @ [0, 0, 1]).round(2),
                  "tcpL", ctx.ac.tcp("left").translation().round(3), "fz", round(float(fz), 1))
        if a.trace:
            m, d = w.model, w.data
            for i in range(d.ncon):
                c = d.contact[i]
                b1, b2 = m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name
                for x, y in ((b1, b2), (b2, b1)):
                    if x.startswith("carton") and not y.startswith("carton") and y != "world" and (x, y) not in seen:
                        seen.add((x, y))
                        print("   HIT", round(d.time, 2), ctx.step_name, x, y, m.geom(c.geom1).name, m.geom(c.geom2).name)

    def log(msg, **kw):
        base_log(msg, **kw)
        if msg in GT_EVENTS:
            print_gt(w, msg)
        if msg == "carton estimate":                                        # estimate vs truth at the moment the flaps are planned
            cp_, cR_ = gt.carton_pose(w, "A" if w.ep["size"] == "S" else "B")
            print(f"   GT[carton] xy {cp_[:2].round(3)} yaw {np.degrees(np.arctan2(cR_[1, 0], cR_[0, 0])):.1f}")
        if msg in ("slide done", "pre-pinch err (m,deg)"):                  # estimate vs truth where the pinch is planned
            p_, R_ = gt.item_pose(w)
            print(f"   EST[{msg}] item {est.item.pos.round(3)} yaw {np.degrees(est.item.yaw):.1f} | GT {p_.round(3)} "
                  f"yaw {np.degrees(np.arctan2(R_[1, 0], R_[0, 0])):.1f} | edge_x {ctx.edge_x}")

    if a.f1_at is not None:
        w.faults.f1_delay = a.f1_at
    w.faults.f1_repeat = a.f1_repeat
    if a.f1_anywhere:
        w.fault_support_only = False
    if a.blackout:
        w.faults.blackouts.append(tuple(a.blackout))
    if a.f1_side:
        w.faults.f1_side = a.f1_side
    ctx.update, ctx.log = update, log
    ctx.update(w.step(None, n=1))          # same start-up sequence as experiments/run_batch.py
    for _ in range(100):
        ctx.update(w.step(None, n=10))
    marks = {"stop_after": a.until}
    try:
        drive(w, ctx, pick_and_pack(ctx, lambda: last["img"], marks, recovery=not a.no_recovery),
              max_ticks=int((a.max_sim or 600) / 0.02), monitor=None if a.no_recovery else task_monitor)
    except Exception as e:          # keep going: the ground-truth state at the failure is the point of this tool
        print("EXC", type(e).__name__, e)

    print("hold_time", round(w.faults.hold_time, 1))
    print("fault events:", [(round(t_, 1), n_, kw) for t_, n_, kw in w.faults.events])
    print_gt(w, "end")
    carton = "A" if w.ep["size"] == "S" else "B"
    print("step3", gt.item_in_carton(w, carton)[0])
    for c in "AB":
        print("flaps", c, flap_angles(w, c))
    if a.save:
        with open(f"out/snap_after_step4_seed{a.seed}.pkl", "wb") as f:
            pickle.dump(dict(snap=w.get_state(), ep=w.ep, seed=a.seed), f)
        print("saved")


if __name__ == "__main__":
    main()
