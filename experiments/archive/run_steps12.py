import sys, numpy as np
from sim.world import World
from fsm.context import Ctx, drive
from fsm import skills
from experiments.oracle import OracleEst

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
w = World(seed=seed, render=False, f1=False, f2=False)
ctx = Ctx(est=OracleEst(w), collisions=(len(sys.argv) < 3))
print(w.ep)

def task():
    yield from skills.slide_to_edge(ctx)
    yield from skills.edge_pinch(ctx)
    yield from skills.pivot_pick(ctx)

def report(c):
    pass

ok = drive(w, ctx, task())
d = w.data
print("done", ok, "item pos", d.body("item").xpos.round(3), "grip", {s: round(ctx.pkt.grip[s], 3) for s in ("left", "right")})
R = d.body("item").xmat.reshape(3, 3)
print("item normal (top face dir)", (R @ np.array([0, 0, 1])).round(2))
