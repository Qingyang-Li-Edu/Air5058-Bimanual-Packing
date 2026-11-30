import sys, copy, numpy as np
from types import SimpleNamespace
from sim.scene_builder import load_cfg, HOME_Q
from control.arm_ctrl import ArmCtrl, SIDES
from fsm.context import Ctx
from fsm import skills

def feas(bx, bz, tilt_deg, size="M", xslide=None, verbose=False):
    cfg = copy.deepcopy(load_cfg()); cfg["arms"].update(base_x=bx, base_z=bz)
    skills.PINCH_TILT = np.radians(tilt_deg)
    ctx = Ctx(cfg)
    ctx.ac.pkt = SimpleNamespace(q={s: np.array(HOME_Q) for s in SIDES})
    for s in SIDES:
        for a, v in zip(ctx.ac.qadr[s], HOME_Q):
            ctx.ac.q_full[a] = v
    ctx.ac.ik.set_q(ctx.ac.q_full)
    hx, hy, hz = cfg["items"][size]["half"]
    ctx.est = SimpleNamespace(item=SimpleNamespace(pos=np.array([cfg["table"]["edge_x"] - 0.04 + hx, 0.0, hz]), yaw=0.0,
                                                  half=np.array([hx, hy, hz]), size=size))
    ctx.t = 0
    try:
        skills.plan_pick(ctx)
        return True
    except Exception as e:
        return False

if __name__ == "__main__":
    import itertools
    for bz in (-0.45, -0.35, -0.25, -0.15):
        row = []
        for bx in (-0.30, -0.22, -0.14, -0.06):
            row.append((bx, feas(bx, bz, 0)))
        print(bz, row, flush=True)
