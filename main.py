"""End-to-end demo: one seeded episode (R1/R2 random init, optional F1/F2 faults), HUD video, log and figures.

    python main.py --seed 402 --f1 --f2             # full run with faults -> out/run_402/
    python main.py --seed 402 --f1 --f2 --no-recovery
    python main.py --seed 402 --f2 --blackout 4 7   # 3 s camera outage (WAIT_SENSOR)
    python main.py --seed 303 --f1 --f1-anywhere --f1-at 8 --out out/fail_well   # failure case: drop over the well
Outputs in --out: run.mp4 (HUD: Current Step / Uncertainty Triggered), run.npz + run_events.json (log), fig_*.png.
"""
import argparse
import json

from eval import ground_truth as gt
from fsm.context import Ctx, drive
from fsm.task_fsm import monitor, run_task
from perception.estimator import ItemEstimator
from sim.scene_builder import load_cfg
from sim.world import World
from viz.plots import make_all
from viz.recorder import RunRecorder


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--f1", action="store_true")
    ap.add_argument("--f2", action="store_true")
    ap.add_argument("--no-recovery", action="store_true")
    ap.add_argument("--blackout", type=float, nargs=2, metavar=("T0", "T1"), help="camera down between these sim times (--f2)")
    ap.add_argument("--f1-at", type=float, default=None, help="force the F1 onset (s into the hold)")
    ap.add_argument("--f1-repeat", type=int, default=0, help="re-arm F1 this many more times (failure case: retry cap)")
    ap.add_argument("--f1-anywhere", action="store_true", help="F1 may also fire while the item hangs over the well (failure case)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--max-sim", type=float, default=600.0)
    a = ap.parse_args()
    out = a.out or f"out/run_{a.seed}"

    cfg = load_cfg()
    w = World(cfg, seed=a.seed, f1=a.f1, f2=a.f2, render=True)
    if a.blackout:
        w.faults.blackouts.append(tuple(a.blackout))
    if a.f1_anywhere:
        w.fault_support_only = False
    if a.f1_at is not None:
        w.faults.f1_delay = a.f1_at
    w.faults.f1_repeat = a.f1_repeat
    est = ItemEstimator(cfg)
    ctx = Ctx(cfg, est=est)
    last = {"img": None}
    base_update = ctx.update

    def update(pkt):
        if pkt.overhead is not None:
            last["img"] = pkt.overhead
        base_update(pkt)
    ctx.update = update
    rec = RunRecorder(w, ctx, out, video=not a.no_video)
    ctx.update(w.step(None, n=1))
    for _ in range(100):                      # settle + first frames before the task starts
        ctx.update(w.step(None, n=10))
    marks = {}
    err = None
    try:
        ok = drive(w, ctx, run_task(ctx, lambda: last["img"], marks, recovery=not a.no_recovery),
                   max_ticks=int(a.max_sim / 0.02), on_tick=rec.on_tick, monitor=None if a.no_recovery else monitor)
    except Exception as e:                    # the log of a failed run is the failure-case material
        ok, err = False, f"{type(e).__name__}: {e}"
    carton = "B" if w.ep["size"] == "M" else "A"
    sealed, info = gt.carton_sealed(w, carton)
    result = dict(seed=a.seed, finished=bool(ok), error=err, sealed_ok=bool(sealed), carton_ok=marks.get("carton") == carton,
                  sim_time=round(w.data.time, 1), recoveries=marks.get("recoveries", []),
                  faults=[(round(t, 1), n) for t, n, _ in w.faults.events if not n.startswith("F2_") or "blackout" in n][:12],
                  f2_events=sum(n.startswith("F2_") for _, n, _ in w.faults.events))
    rec.save()
    make_all(out, keyframes=rec.keyframes)
    json.dump(result, open(f"{out}/result.json", "w"), indent=1)
    print("RESULT", json.dumps(result))
    print("outputs in", out)


if __name__ == "__main__":
    main()
