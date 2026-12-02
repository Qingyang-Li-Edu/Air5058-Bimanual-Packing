"""Seeded v1.5 trials and paired ablations."""
import argparse
import contextlib
import io
import json
from concurrent.futures import ProcessPoolExecutor, as_completed
from multiprocessing import get_context
from pathlib import Path

from eval import ground_truth as gt
from fsm.context import Ctx, drive
from fsm.task_fsm import TaskAbort, run_task, supervision
from perception.estimator import ProductEstimator
from sim.world import World


def run_one(seed, f1=True, f2=True, recovery=True, ablate=None, f2_persistent=False,
            f1_at=None, f1_force=None, out=None, video=True, max_sim=600.0, f2_blackout=None):
    w = World(seed=seed, f1=f1, f2=f2)
    if f2_persistent or f2_blackout is not None:      # scripted case studies force the fault on
        w.faults.enable_f2 = True
    if f1_at is not None or f1_force is not None:
        w.faults.enable_f1 = True
    if f2_persistent:
        w.faults.link_window = None
        w.faults.blackouts.append((0.0, max_sim + 1.0))
    if f2_blackout is not None:
        w.faults.link_window = None
        w.faults.blackouts.append(tuple(f2_blackout))
    if f1_at is not None:
        w.faults.f1_by_hold, w.faults.f1_at = False, f1_at
    if f1_force is not None:
        w.faults.f1_force *= f1_force / sum(w.faults.f1_force ** 2) ** 0.5
    ctx = Ctx(w.cfg, est=ProductEstimator(w.cfg, w.commissioning_frame(), robust=ablate != "nofilter"))
    ctx.admittance = ablate != "noadm"
    rec = None
    if out is not None:
        from viz.recorder import RunRecorder
        rec = RunRecorder(w, ctx, out, video=video)
    err, finished = None, False
    try:
        try:
            finished = drive(w, ctx, run_task(ctx, recovery), monitor=supervision(recovery),
                             on_tick=rec.on_tick if rec else None, max_ticks=int(max_sim / ctx.dt))
            if not finished:
                err = "simulation timeout"
        except TaskAbort as e:
            err = str(e)
        score, details = gt.score(w)
        r = dict(seed=seed, kind=w.kind, locked_kind=ctx.kind, success=bool(finished and score),
                 state=ctx.state, error=err, sim_s=round(ctx.t, 3), score=details,
                 recovery_attempts=sum(name in ("recovery started", "protective recovery started")
                                       for _, name, _ in ctx.events),
                 recoveries=sum(name in ("recovery succeeded", "protective stop reset") for _, name, _ in ctx.events),
                 protective_stops=sum(name == "F1_protective_stop" for _, name, _ in w.faults.events),
                 protective_resets=sum(name == "station_protective_reset" for _, name, _ in w.faults.events),
                 grasp_recoveries=sum(name == "product regrasped" for _, name, _ in ctx.events),
                 waits=sum(name == "WAIT_SENSOR" for _, name, _ in ctx.events),
                 resumed=sum(name == "sensor ready" for _, name, _ in ctx.events),
                 f1=[dict(t=round(t, 3), **kw) for t, name, kw in w.faults.events if name == "F1_collision"],
                 f2={name: sum(n == name for _, n, _ in w.faults.events)
                     for name in ("F2_drop", "F2_loss", "F2_blackout_start", "F2_link_lost")},
                 faults=w.faults.events, events=ctx.events)
        if rec is not None:
            from viz.plots import make_all
            rec.finish()
            rec.save()
            make_all(out, keyframes=rec.keyframes)
            Path(out, "result.json").write_text(json.dumps(r, indent=2, default=float))
        return r
    finally:
        if rec is not None:
            rec.close()
        w.close()


def _trial(seed, recovery, ablate, f1, f2, f2_persistent, out, video):
    with contextlib.redirect_stdout(io.StringIO()):
        return run_one(seed, f1=f1, f2=f2, recovery=recovery, ablate=ablate, f2_persistent=f2_persistent,
                       out=out, video=video)


def summarize(rows):
    attempts = sum(r["recovery_attempts"] for r in rows)
    recoveries = sum(r["recoveries"] for r in rows)
    return dict(trials=len(rows), success=sum(r["success"] for r in rows),
                f1_triggered=sum(bool(r["f1"]) for r in rows),
                f2_triggered=sum(any(r["f2"].values()) for r in rows),
                link_outages=sum(r["f2"]["F2_link_lost"] for r in rows),
                protective_stops=sum(r["protective_stops"] for r in rows),
                protective_resets=sum(r["protective_resets"] for r in rows),
                grasp_recoveries=sum(r["grasp_recoveries"] for r in rows),
                recovery_attempts=attempts, recoveries=recoveries,
                recovery_rate=recoveries / attempts if attempts else None,
                waits=sum(r["waits"] for r in rows), resumed=sum(r["resumed"] for r in rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--n", type=int, default=10)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--f1", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--f2", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--no-recovery", action="store_true")
    parser.add_argument("--ablate", choices=("nofilter", "noadm"))
    parser.add_argument("--f2-persistent", action="store_true")
    parser.add_argument("--compare", action="store_true", help="Run the same seeds in all four modes")
    parser.add_argument("--video", action="store_true", help="Also render a HUD video for every trial")
    parser.add_argument("--out", type=Path, default=Path("out/v1.5/batch"))
    args = parser.parse_args()
    seeds = range(args.start, args.start + args.n)
    modes = [(True, None), (False, None), (True, "nofilter"), (True, "noadm")] if args.compare else [
        (not args.no_recovery, args.ablate)]
    results = {ablate or ("full" if recovery else "no-recovery"): [] for recovery, ablate in modes}
    args.out.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(args.workers, mp_context=get_context("spawn")) as pool:
        jobs = {}
        for recovery, ablate in modes:
            mode = ablate or ("full" if recovery else "no-recovery")
            for seed in seeds:
                trial_out = args.out / mode / f"seed_{seed}"
                job = pool.submit(_trial, seed, recovery, ablate, args.f1, args.f2, args.f2_persistent,
                                  trial_out, args.video)
                jobs[job] = mode
        for job in as_completed(jobs):
            mode = jobs[job]
            row = job.result()
            results[mode].append(row)
            print(mode, json.dumps({k: v for k, v in row.items() if k not in ("faults", "events")}, default=float),
                  flush=True)
    summary = {}
    for mode, rows in results.items():
        rows.sort(key=lambda r: r["seed"])
        summary[mode] = summarize(rows)
        (args.out / f"{mode}.json").write_text(json.dumps(rows, indent=2, default=float))
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2))
    if args.compare:
        from viz.plots import compare
        compare(summary, args.out)
    print("SUMMARY", json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
