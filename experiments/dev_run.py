"""Development harness: run skills of the packing cell against one seeded world and check the outcome from ground
truth (this script, like eval/, may read it).

    python -m experiments.dev_run SEED SKILL [SKILL ...]      e.g.  python -m experiments.dev_run 1 step1
"""
import argparse

import numpy as np

from eval import ground_truth as gt
from experiments.devtools import Monitor, load_snapshot, save_snapshot
from fsm import skills as sk
from fsm.context import Ctx, drive
from perception.estimator import ProductEstimator
from sim.scene_builder import load_cfg
from sim.world import World

CARTON = {"PLATE": "A", "VASE": "B"}


def setup(seed, f1=False, f2=False, render=True):
    cfg = load_cfg()
    w = World(cfg, seed=seed, f1=f1, f2=f2, render=render)
    est = ProductEstimator(cfg, w.commissioning_frame()) if render else None
    ctx = Ctx(cfg, est=est)
    for _ in range(100):                      # belt delivers the product, first frames arrive
        ctx.update(w.step(None, n=10))
    return w, ctx


def report_cushion(w, c, role):
    d = w.data
    cp = d.body(f"carton{c}").xpos
    cu = d.body(f"cushion_{role}{c}").xpos
    inside = gt.body_in_carton(w, f"cushion_{role}{c}", c)
    print(f"  GT: {role} cushion {c} rel. carton {np.round(cu - cp, 3)} inside={inside[1]}  carton y={cp[1]:.3f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("seed", type=int)
    ap.add_argument("skills", nargs="+")
    ap.add_argument("--viewer", action="store_true", help="live 3D view (run with mjpython on macOS)")
    ap.add_argument("--video", action="store_true", help="save out/v1/dev_<seed>.mp4, also when the run crashes")
    ap.add_argument("--save-snap", metavar="NAME", help="snapshot after the last skill")
    ap.add_argument("--from-snap", metavar="NAME", help="resume from a snapshot instead of the start")
    a = ap.parse_args()
    seed = a.seed
    w, ctx = setup(seed)
    if a.from_snap:
        load_snapshot(a.from_snap, w, ctx)
    mon = Monitor(w, ctx, f"dev_{seed}", viewer=a.viewer, video=a.video)
    run_hook[0] = mon.on_tick
    c = CARTON[w.kind]
    print("kind", w.kind, "estimator:", ctx.est.kind, "pose", np.round(ctx.est.pose, 3), flush=True)
    try:
        run_skills(a.skills, w, ctx, c)
        if a.save_snap:
            save_snapshot(a.save_snap, w, ctx)
    except Exception:
        save_snapshot("crash", w, ctx)                  # resume / inspect from the failing moment
        raise
    finally:
        mon.save()
        mon.close()


run_hook = [None]


def run(w, ctx, gen, **kw):
    return drive(w, ctx, gen, on_tick=run_hook[0], **kw)


def run_skills(names, w, ctx, c):
    for name in names:
        if name == "slide":
            run(w, ctx, sk.slide_to_edge(ctx))
            p = w.data.body("item").xpos
            print("  GT plate", p.round(3), "est", ctx.est.pose.round(3))
        if name == "pinch":
            run(w, ctx, sk.pinch_plate(ctx))
            p = w.data.body("item").xpos
            print("  GT plate", p.round(3), "pads", w.pinching(), "peak g", round(w.item_force_peak / (w.ep["mass"] * 9.81), 1))
        if name == "hang":
            run(w, ctx, sk.hang_plate(ctx))
            print("  GT plate", w.data.body("item").xpos.round(3), "pads", w.pinching(), "carton y", w.data.body("cartonA").xpos[1].round(3))
        if name == "insert":
            run(w, ctx, sk.insert_plate(ctx))
            Rp = w.data.body("item").xmat.reshape(3, 3)
            Rc = w.data.body("cartonA").xmat.reshape(3, 3)
            yaw_rel = np.degrees(np.arctan2((Rc.T @ Rp)[0, 1], (Rc.T @ Rp)[1, 1]))
            print("  GT plate", w.data.body("item").xpos.round(3), "seated", gt.item_seated(w, "A"), "yaw in carton [deg]", round(float(yaw_rel), 1),
                  "peak g", round(w.item_force_peak / (w.ep["mass"] * 9.81), 1))
        if name == "step4":
            run(w, ctx, sk.place_top_cushion(ctx, c))
            report_cushion(w, c, "top")
        if name == "step5":
            def flaps_now():
                return {k.split("_")[-1]: round(float(np.degrees(w.data.qpos[f["qadr"]])), 1) for k, f in w.flaps.items() if f["carton"] == c}
            ctx.hook = lambda label: print(f"  [{ctx.t:6.1f}] {label}: flaps deg", flaps_now(), flush=True)
            run(w, ctx, sk.fold_flaps(ctx, c))
            print("  flaps deg", {k.split("_")[-1]: round(float(np.degrees(w.data.qpos[f["qadr"]])), 1) for k, f in w.flaps.items() if f["carton"] == c})
        if name == "step6":
            run(w, ctx, sk.step6_press_follow(ctx, c))
            flaps = {k.split("_")[-1]: round(float(np.degrees(w.data.qpos[f["qadr"]])), 1)
                     for k, f in w.flaps.items() if f["carton"] == c}
            y = float(w.data.body(f"carton{c}").xpos[1])
            front = y + w.cfg["cartons"][c]["inner"][1] / 2 + w.cfg["cartons"]["board"]
            closed = max(flaps.values()) < 10.0
            complete = bool(w.taped and front >= w.cfg["line"]["exit_y"] and closed)
            print("  step6", {"carton_y": round(y, 3), "carton_front_y": round(front, 3), "flaps_deg": flaps, "sealed": bool(w.taped),
                                "closed": closed, "complete": complete,
                                "peak g": round(w.item_force_peak / (w.ep["mass"] * 9.81), 1)})
        if name == "vgrasp":
            run(w, ctx, sk.grasp_vase(ctx))
            print("  GT vase", w.data.body("item").xpos.round(3), "pads", w.pinching(), "peak g", round(w.item_force_peak / (w.ep["mass"] * 9.81), 1))
        if name == "vinsert":
            ctx.ac.station["carton_advance"] = "go"
            run(w, ctx, sk.insert_vase(ctx))
            print("  GT vase", w.data.body("item").xpos.round(3), "seated", gt.item_seated(w, "B"), "peak g", round(w.item_force_peak / (w.ep["mass"] * 9.81), 1))
        if name == "step1":
            ctx.ac.station["feed_carton"] = c
            run(w, ctx, sk.wait_status(ctx, "carton_at_prestation"), max_ticks=2000)
            run(w, ctx, sk.place_bottom_cushion(ctx, c))
            report_cushion(w, c, "bottom")


if __name__ == "__main__":
    main()
