"""Steps 1-2 with the real perception pipeline (no ground truth in the loop)."""
import sys, numpy as np
from sim.world import World
from fsm.context import Ctx, drive
from fsm import skills
from perception.estimator import ItemEstimator
from sim.scene_builder import load_cfg

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
cfg = load_cfg()
w = World(cfg, seed=seed, f1=False, f2=False, render=True)
est = ItemEstimator(cfg)
ctx = Ctx(cfg, est=est)
print(w.ep)
# prime the estimator with a few frames
pkt = w.step(None, n=1)
for _ in range(15):
    pkt = w.step(ctx.ac.cmd() if False else None, n=10)
    ctx.update(pkt)

def task():
    yield from skills.slide_to_edge(ctx)
    yield from skills.edge_pinch(ctx)
    ctx.est.attach(ctx.ac)
    yield from skills.pivot_pick(ctx)

ok = drive(w, ctx, task())
d = w.data
print("done", ok, "gt item pos", d.body("item").xpos.round(3), "est", est.item.pos.round(3), "size est", est.item.size, "true", w.ep["size"])
