"""Batch statistics for the pipeline (Steps 1-6; faults off unless --f2): python -m experiments.run_batch --n 20 [--start 0] [--workers 4]"""
import argparse
import json
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np


def run_one(seed, f1=False, f2=False, recovery=True, ablate="", f2_persistent=False, f2_strong=False):
    import contextlib
    import io

    from eval import ground_truth as gt
    from fsm.context import Ctx, drive
    from fsm.pipeline import monitor as task_monitor
    from fsm.pipeline import pick_and_pack
    from perception.estimator import ItemEstimator
    from sim.scene_builder import load_cfg
    from sim.world import World
    cfg = load_cfg()
    if f2_strong:                     # harsher camera chain: ~50 % of frames bad, longer bursts
        cfg["faults"] = dict(p_gb=0.35, p_bg=0.30)
    w = World(cfg, seed=seed, f1=f1, f2=f2, render=True)
    if ablate == "nofilter":          # ablation: raw per-frame measurements, no Kalman / gate / SKU vote
        est = ItemEstimator(cfg, use_filter=False, use_gate=False, use_vote=False)
    else:
        est = ItemEstimator(cfg)
    if ablate == "noadm":             # ablation: no force regulation (admittance offset forced to zero)
        from fsm import skills
        skills.FORCE_CONTROL = False
    w.faults.persistent_bad = f2_persistent
    ctx = Ctx(cfg, est=est)
    last = {"img": None}
    upd = ctx.update
    def u(pkt):
        if pkt.overhead is not None:
            last["img"] = pkt.overhead
        upd(pkt)
    ctx.update = u
    pkt = w.step(None, n=1)
    for _ in range(100):
        pkt = w.step(None, n=10); ctx.update(pkt)
    marks = {"probe": lambda: [np.round(w.data.body(f'carton{c}').xpos[:2] - np.array(cfg['cartons'][c]['center']), 3).tolist() for c in 'AB']}
    ctx.probe = marks["probe"]
    res = dict(seed=seed, size=w.ep["size"], sku_up=w.ep["sku_up"], ballast=round(w.ep["ballast_mass"], 2))
    t0 = time.time()
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            ok = drive(w, ctx, pick_and_pack(ctx, lambda: last["img"], marks, recovery=recovery), max_ticks=30000,
                      monitor=task_monitor if recovery else None)
        res["finished"] = bool(ok)
        res["error"] = None if ok else "timeout"
    except Exception as e:
        res["finished"] = False
        res["error"] = f"{type(e).__name__}: {e}"[:120]
    true_carton = "B" if w.ep["size"] == "M" else "A"
    res["carton_ok"] = marks.get("carton") == true_carton
    res["step3_ok"], info = gt.item_in_carton(w, true_carton)
    res["info"] = {k: info[k] for k in ("rel", "flat", "inside", "below_rim", "carton_shift")}
    res["step4_ok"] = res["step3_ok"] and gt.pad_on_item(w, true_carton)
    res["sealed_ok"], res["sealed_info"] = gt.carton_sealed(w, true_carton)
    res["full_ok"] = bool(res["sealed_ok"] and res["carton_ok"])
    res["qp_fallback"] = getattr(ctx.ac, "n_fallback", 0); res["qp_hold"] = getattr(ctx.ac, "n_hold", 0)
    res["probes"] = {k: v[1] for k, v in ctx.probes.items()}
    res["marks"] = {k: (round(v, 1) if isinstance(v, float) else v) for k, v in marks.items() if k != "probe"}
    res["faults"] = [(round(t_, 1), n_, kw) for t_, n_, kw in w.faults.events]
    res["recoveries"] = marks.get("recoveries", [])
    res["wall_s"] = round(time.time() - t0, 1)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=10); ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--workers", type=int, default=4); ap.add_argument("--f2", action="store_true"); ap.add_argument("--f1", action="store_true"); ap.add_argument("--no-recovery", action="store_true"); ap.add_argument("--seeds", type=str, default="")
    ap.add_argument("--ablate", default="", choices=["", "nofilter", "noadm"]); ap.add_argument("--f2-persistent", action="store_true"); ap.add_argument("--f2-strong", action="store_true")
    ap.add_argument("--no-record", action="store_true", help="do not append the result to PROGRESS.md")
    a = ap.parse_args()
    seeds = [int(x) for x in a.seeds.split(',')] if a.seeds else list(range(a.start, a.start + a.n))
    from experiments.record import code_version
    version = code_version()          # taken at start: workers import the sources now
    out = []
    with ProcessPoolExecutor(a.workers) as ex:
        for r in ex.map(run_one, seeds, [a.f1] * len(seeds), [a.f2] * len(seeds), [not a.no_recovery] * len(seeds), [a.ablate] * len(seeds), [a.f2_persistent] * len(seeds), [a.f2_strong] * len(seeds)):
            out.append(r); print(json.dumps(r), flush=True)
    n = len(out)
    s3 = sum(r["step3_ok"] for r in out); s4 = sum(r["step4_ok"] for r in out); s6 = sum(r["full_ok"] for r in out)
    print(f"SUMMARY n={n} step3_ok={s3} step4_ok={s4} full_ok={s6} finished={sum(r['finished'] for r in out)}")
    ftag = ('_f1' if a.f1 else '') + ('_f2' if a.f2 else '') + ('_norec' if a.no_recovery else '') + (f'_{a.ablate}' if a.ablate else '') + ('_persist' if a.f2_persistent else '') + ('_strong' if a.f2_strong else '')
    tag = f"{seeds[0]}_{len(seeds)}{ftag}"
    json.dump(out, open(f"out/batch_{tag}.json", "w"), indent=1)
    if not a.no_record:
        from experiments.record import append_progress
        by = {}
        for r in out:
            k = by.setdefault(r["size"], [0, 0]); k[0] += r["full_ok"]; k[1] += 1

        def why(r):
            if r["error"]:
                return r["error"]
            if not r["step4_ok"]:
                return "not flat" if not r["info"]["flat"] else "outside/high"
            si = r["sealed_info"]
            return "not sealed: " + ", ".join(k for k in ("in_lane", "closed", "contents") if not si[k])
        fails = [f"{r['seed']}({r['size']}: {why(r)})" for r in out if not r["full_ok"]]
        append_progress(f"run_batch seeds {seeds[0]}..{seeds[-1]}{' F1' if a.f1 else ''}{' F2' if a.f2 else ''}{' no-recovery' if a.no_recovery else ''}{' ablate=' + a.ablate if a.ablate else ''}{' F2-persistent' if a.f2_persistent else ''}{' F2-strong' if a.f2_strong else ''}", [
            f"Steps 1-6 (F1 {'on' if a.f1 else 'off'}, F2 {'on' if a.f2 else 'off'}): sealed+correct carton {s6}/{n} ({100 * s6 / n:.0f}%); "
            f"step3 {s3}/{n}, step4 {s4}/{n}; " + ", ".join(f"{k} {v[0]}/{v[1]}" for k, v in sorted(by.items())),
            "failures: " + (", ".join(fails) if fails else "none"),
            f"raw: out/batch_{tag}.json"], version=version)
