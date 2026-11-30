"""Development harness: load the post-Step-3 snapshot and run later skills (vision pipeline, no GT in the controller)."""
import sys, pickle, numpy as np, mujoco, imageio
from sim.world import World
from fsm.context import Ctx, drive
from fsm import skills
from perception.estimator import ItemEstimator
from sim.scene_builder import load_cfg
from eval import ground_truth as gt

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
what = sys.argv[2] if len(sys.argv) > 2 else "pad"
cfg = load_cfg()
src = sys.argv[3] if len(sys.argv) > 3 else "step3"
d = pickle.load(open(f"out/snap_after_{src}_seed{seed}.pkl", "rb"))
w = World(cfg, seed=seed, f1=False, f2=False, render=True)
w.set_state(d["snap"])
est = ItemEstimator(cfg)
est.size_foot = w.ep["size"]
ctx = Ctx(cfg, est=est)
carton = "B" if w.ep["size"] == "M" else "A"
for _ in range(3):
    pkt = w.step(w.cmd, n=10); ctx.update(pkt)
ctx.ac.tare()
last_img = {"img": None}
orig_update = ctx.update
def upd(pkt):
    if pkt.overhead is not None:
        last_img["img"] = pkt.overhead
    orig_update(pkt)
ctx.update = upd
rend = mujoco.Renderer(w.model, 480, 640)
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
def shot(name, lookat=(0.12, 0.28, -0.15), dist=0.7, az=-90, el=-25):
    cam.lookat[:] = lookat; cam.distance = dist; cam.azimuth = az; cam.elevation = el
    rend.update_scene(w.data, camera=cam); imageio.imwrite(f"out/{name}.png", rend.render())

def task():
    if what in ("pad", "all"):
        yield from skills.place_pad(ctx, carton, lambda: last_img["img"])
        shot("after_pad")
        pickle.dump(dict(snap=w.get_state(), ep=w.ep, seed=seed), open(f"out/snap_after_step4_seed{seed}.pkl", "wb"))
    if what in ("flaps", "all"):
        yield from skills.fold_flaps(ctx, carton, lambda: last_img["img"])
        shot("after_flaps")
    if what in ("push", "all"):
        yield from skills.sync_push(ctx, carton, lambda: last_img["img"])
        shot("after_push")

_k = [0]
_pc = {}
def tick(c):
    cp_ = w.data.body('cartonB').xpos[:2].copy()
    if 'p0' not in _pc: _pc['p0'] = cp_.copy()
    if np.linalg.norm(cp_ - _pc['p0']) > 0.01 and not _pc.get('d'):
        m_, d_ = w.model, w.data
        print('   CARTON MOVED t=%.1f' % c.t, cp_.round(3), 'tcpL', c.ac.tcp('left').translation().round(3), 'tcpR', c.ac.tcp('right').translation().round(3))
        for i in range(d_.ncon):
            cc = d_.contact[i]; a_, b_ = m_.body(m_.geom_bodyid[cc.geom1]).name, m_.body(m_.geom_bodyid[cc.geom2]).name
            if ('cartonB' in a_ or 'cartonB' in b_) and 'world' not in (a_, b_) and cc.dist < 0.002:
                print('      contact', a_, b_, round(cc.dist, 4))
        _pc['d'] = True
    _pc['p'] = cp_
    if c.step_name.startswith("STEP5"):
        _k[0] += 1
        if _k[0] % 25 == 0 and 600 <= _k[0] <= 900:
            shot(f"g{_k[0]//25:03d}", lookat=(0.1, 0.34, -0.3), dist=0.65, az=-90, el=-89)
            dd_ = w.data
            print('   FL', [round(float(np.degrees(dd_.joint(f'cartonB_minorj{s_}').qpos[0])), 1) for s_ in (-1, 1)], 'majors', [round(float(np.degrees(dd_.joint(f'cartonB_majorj{s_}').qpos[0])), 1) for s_ in (-1, 1)])
            print(f"   t={c.t:.1f} carton", w.data.body("cartonB").xpos.round(3), "tcpL", c.ac.tcp("left").translation().round(3), "tcpR", c.ac.tcp("right").translation().round(3))
ok = drive(w, ctx, task(), on_tick=tick)
print("done", ok)
dd = w.data
print("carton B flaps (deg): majors", [round(float(np.degrees(dd.joint(f"cartonB_majorj{s_}").qpos[0])), 1) for s_ in (-1, 1)],
      "minors", [round(float(np.degrees(dd.joint(f"cartonB_minorj{s_}").qpos[0])), 1) for s_ in (-1, 1)], "carton pos", dd.body("cartonB").xpos.round(3))
print("pad pos", w.data.body("pad_left").xpos.round(3), w.data.body("pad_right").xpos.round(3))
for c in "AB":
    print(c, gt.item_in_carton(w, c)[0])
