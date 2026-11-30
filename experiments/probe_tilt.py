"""Dev probe: run a seed up to the hanging grasp, then roll out the Step-3 tilt path offline and report where the
tracking error comes from (error vs path parameter, and the closest collision pair). Optionally re-evaluate with
other carton-A riser heights / positions (planner-side only). Usage:
  python -m experiments.probe_tilt 120 [--riser 0.05,0.07] [--ax 0.15,0.17] [--ay=-0.28,-0.25]"""
import argparse
import contextlib
import copy
import io

import mujoco as mj
import numpy as np

from control.arm_ctrl import ArmCtrl
from control.ik import SIDES
from fsm import skills
from fsm.context import Ctx, drive
from perception.estimator import ItemEstimator
from sim.scene_builder import load_cfg
from sim.world import World

ap = argparse.ArgumentParser()
ap.add_argument("seed", type=int)
ap.add_argument("--riser", default="")
ap.add_argument("--ax", default="")
ap.add_argument("--ay", default="")
a = ap.parse_args()
cfg = load_cfg()
w = World(cfg, seed=a.seed, f1=False, f2=False, render=True)
est = ItemEstimator(cfg); ctx = Ctx(cfg, est=est)
ctx.update(w.step(None, n=1))
for _ in range(100):
    ctx.update(w.step(None, n=10))


def to_hang(ctx):
    yield from skills.slide_to_edge(ctx)
    yield from skills.edge_pinch(ctx)
    ctx.est.attach(ctx.ac)
    yield from skills.pivot_pick(ctx)



with contextlib.redirect_stdout(io.StringIO()):
    drive(w, ctx, to_hang(ctx), max_ticks=20000)
carton = "A" if est.item.size == "S" else "B"
q0 = {s: ctx.pkt.q[s].copy() for s in SIDES}
T0 = {s: ctx.ac.tcp(s) for s in SIDES}
print("hang TCP", {s: T0[s].translation().round(3).tolist() for s in SIDES}, "carton", carton, "est", np.round(est.carton_pose(carton), 3))


def closest_pair(ac):
    m = ac.model
    d = mj.MjData(m); d.qpos[:] = ac.ik.cfg.q; mj.mj_kinematics(m, d)
    best = (1e9, None)
    lim = ac.ik.limits[-1]
    ft = np.zeros(6)
    for g1, g2 in lim.geom_id_pairs:
        dist = mj.mj_geomDistance(m, d, g1, g2, 0.1, ft)
        if dist < best[0]:
            best = (dist, (m.geom(g1).name or m.body(m.geom_bodyid[g1]).name, m.geom(g2).name or m.body(m.geom_bodyid[g2]).name))
    return best


def evaluate(ac, cfg_):
    ctx.cfg = cfg_
    ac.ik.set_target_carton(carton)
    for phi, xe, ze in [(30.0, 0.0, 0.0), (35.0, 0.0, 0.0), (40.0, 0.0, 0.0), (30.0, 0.0, 0.03)]:
        tr = []
        err, mg = ac.rollout(q0, skills.tilt_path(ctx, carton, T0, phi, xe, ze), n=140, _trace=tr)
        worst = max(tr, key=lambda t: t[1]) if tr else None
        info = ""
        if worst is not None:
            ac.ik.set_q(worst[2]); cp = closest_pair(ac); ac.ik.set_q(ac.q_full)
            info = f"worst at a={worst[0]:.2f} e={worst[1]*1000:.1f}mm closest={cp[0]*1000:.1f}mm {cp[1]}"
        # error profile by phase
        prof = {ph: round(max([t[1] for t in tr if lo < t[0] <= hi] or [0]) * 1000, 1)
                for ph, (lo, hi) in dict(carry=(0, .25), down=(.25, .4), lower=(.4, .6), tilt=(.6, 1.0)).items()}
        print(f"   phi={phi} xe={xe} ze={ze}: err={err*1000:.1f}mm mg={mg:.1f} {prof} {info}")
    ac.ik.set_target_carton(None)
    ctx.cfg = cfg


print("== current config")
evaluate(ctx.ac, cfg)
risers = [float(x) for x in a.riser.split(",")] if a.riser else []
axs = [float(x) for x in a.ax.split(",")] if a.ax else []
ays = [float(x) for x in a.ay.split(",")] if a.ay else [cfg["cartons"]["A"]["center"][1]]
for r in risers or [cfg["cartons"]["A"].get("riser", 0.0)]:
  for x in axs or [cfg["cartons"]["A"]["center"][0]]:
    for y in ays:
        if not a.riser and not a.ax and not a.ay:
            break
        c2 = copy.deepcopy(cfg); c2["cartons"]["A"]["riser"] = r; c2["cartons"]["A"]["center"][0] = x; c2["cartons"]["A"]["center"][1] = y
        ac2 = ArmCtrl(c2, ctx.dt); ac2.update(ctx.pkt); ac2.f_tare = ctx.ac.f_tare
        est.carton_obs["A"] = [np.array([x, y, 0.0])] * 3
        print(f"== riser={r} A=({x},{y})")
        evaluate(ac2, c2)
