"""Fault-free Step 1-6 regression with per-stage force and contact attribution."""
import argparse
import json
from collections import Counter, deque
from concurrent.futures import ProcessPoolExecutor, as_completed
from multiprocessing import get_context

import mujoco
import numpy as np

from eval import ground_truth as gt
from experiments.dev_run import CARTON, run_skills, setup
from experiments.devtools import load_snapshot
from sim.scene_builder import load_cfg
from sim.uncertainty import sample_episode

CHAINS = {
    "VASE": ("step1", "vgrasp", "vinsert", "step4", "step5", "step6"),
    "PLATE": ("step1", "slide", "pinch", "hang", "insert", "step4", "step5", "step6"),
}


class ForceTrace:
    """Read the same 10 ms force window used by the item-intact evaluation."""

    def __init__(self, world, ctx, trace):
        self.world, self.ctx, self.trace = world, ctx, trace
        self.weight = world.ep["mass"] * 9.81
        self.monitor = world._monitor_item_force
        self.window = deque(maxlen=world._fwin.maxlen)
        self.geom_names = [world.model.geom(g).name or world.model.body(world.model.geom_bodyid[g]).name
                           for g in range(world.model.ngeom)]
        self.stage_t = ctx.t
        self.peak = {}
        self.rail_contacts = {}
        self.fixture_peaks = {}

    def reset(self):
        self.stage_t = self.ctx.t
        self.peak = {}
        self.rail_contacts.clear()
        self.fixture_peaks.clear()

    def __call__(self):
        self.monitor()
        w, ctx = self.world, self.ctx
        active = w.active
        self.window.append({})
        force = np.zeros(6)
        for i, contact in enumerate(w.data.contact):
            a, b = map(int, contact.geom)
            names = (self.geom_names[a], self.geom_names[b])
            item_contact = (a in w.item_gids and b not in w.pad_side
                            or b in w.item_gids and a not in w.pad_side)
            fixture = next((name for name in names if name.startswith(("rail", "sealer", "line_end", "holder_"))), None)
            if fixture and any(name.startswith(("left/", "right/")) for name in names) and contact.efc_address >= 0:
                self.rail_contacts.setdefault(" ~ ".join(names), float(w.data.time))
            if item_contact or (self.trace and fixture):
                mujoco.mj_contactForce(w.model, w.data, i, force)
                if item_contact:
                    key = " ~ ".join(names)
                    self.window[-1][key] = self.window[-1].get(key, 0.0) + float(force[0])
                if self.trace and fixture and force[0] > self.fixture_peaks.get(fixture, {}).get("force_n", 0.0):
                    self.fixture_peaks[fixture] = dict(force_n=float(force[0]), t=w.data.time, pair=names)
        g = sum(w._fwin) / len(w._fwin) / self.weight
        if not self.peak or g > self.peak["g"]:
            pairs = Counter()
            for frame in self.window:
                pairs.update(frame)
            self.peak = dict(g=g, t=w.data.time, stage_s=w.data.time - self.stage_t, skill=ctx.step_name,
                             y=float(w.data.body(f"carton{active}").xpos[1]) if active else None,
                             pairs_n={pair: round(value / len(w._fwin), 3) for pair, value in pairs.most_common()})
            if self.trace:
                self.peak["target_y"] = {s: float(T.translation()[1]) for s, T in ctx.ac.last_target.items()}
                self.peak["gate_down"] = not w.gate_up


def run_episode(seed, stages=None, snapshot=None, trace=False):
    w, ctx = setup(seed, f1=False, f2=False)
    c = CARTON[w.kind]
    if snapshot:
        load_snapshot(snapshot, w, ctx)
    monitor = ForceTrace(w, ctx, trace)
    w._monitor_item_force = monitor
    result = dict(seed=seed, kind=w.kind, stages={}, fixture_contacts=[], fixture_contact_stages={}, error=None)
    try:
        def flaps():
            return {name.rsplit("_", 1)[1]: round(float(np.degrees(w.data.qpos[f["qadr"]])), 3)
                    for name, f in w.flaps.items() if f["carton"] == c}

        for stage in stages or CHAINS[w.kind]:
            monitor.reset()
            print(f"BASELINE stage seed={seed} kind={w.kind} stage={stage} t={ctx.t:.3f}", flush=True)
            try:
                run_skills((stage,), w, ctx, c)
            finally:
                result["stages"][stage] = monitor.peak
                if monitor.rail_contacts:
                    result["fixture_contact_stages"][stage] = dict(monitor.rail_contacts)
                    print(f"BASELINE fixture contacts seed={seed} stage={stage}: {monitor.rail_contacts}", flush=True)
                if stage == "step6":
                    result["fixture_peaks"] = monitor.fixture_peaks
                    result["release_events"] = [(t, msg, data) for t, msg, data in ctx.events if "seam released" in msg]
            if stage == "step5":
                result["step5_flaps"] = flaps()
                result["seam"] = next(data for _, msg, data in reversed(ctx.events) if msg == "major seam ready")
            if stage in ("pinch", "vgrasp") and w.renderer is not None:
                w.renderer.close()
                w.renderer = None
    except Exception as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        result["fixture_contacts"] = sorted({pair for contacts in result["fixture_contact_stages"].values() for pair in contacts})
        result["sealed"] = bool(w.taped)
        result["exit"] = bool(w.status()["carton_at_exit"])
        result["final_flaps"] = flaps()
        result["score"], result["score_detail"] = gt.score(w)
        major_angles = [v for k, v in result.get("step5_flaps", {}).items() if k.startswith("major")]
        result["success"] = bool(result["score"] and result["exit"] and result["error"] is None
                                 and max(result["final_flaps"].values(), default=90) < 10
                                 and len(major_angles) == 2 and max(major_angles) < w.cfg["cartons"]["crease"]["yield_deg"]
                                 and result["seam"]["seam_ok"] and not result["fixture_contacts"])
        print("BASELINE result", json.dumps(result, default=lambda scalar: scalar.item()), flush=True)
        w.close()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, action="append", help="Explicit seeds. Default: first five of each kind.")
    parser.add_argument("--stages", nargs="+")
    parser.add_argument("--snapshot")
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--workers", type=int, default=2)
    args = parser.parse_args()
    seeds = args.seed
    if seeds is None:
        cfg = load_cfg()
        counts = Counter()
        seeds = []
        for seed in range(100):
            kind = sample_episode(cfg, np.random.default_rng(seed))["kind"]
            if counts[kind] < 5:
                counts[kind] += 1
                seeds.append(seed)
            if len(seeds) == 10:
                break
    print(f"BASELINE F1=off F2=off seeds={seeds}", flush=True)
    if len(seeds) == 1:
        rows = [run_episode(seeds[0], args.stages, args.snapshot, args.trace)]
    else:
        with ProcessPoolExecutor(max_workers=args.workers, mp_context=get_context("spawn")) as pool:
            jobs = [pool.submit(run_episode, seed, args.stages, args.snapshot, args.trace) for seed in seeds]
            rows = [future.result() for future in as_completed(jobs)]
    for kind in CHAINS:
        group = [row for row in rows if row["kind"] == kind]
        if group:
            print("BASELINE summary", kind, {k: sum(row[k] for row in group) for k in ("success", "sealed", "exit")},
                  "total", len(group), flush=True)


if __name__ == "__main__":
    main()
