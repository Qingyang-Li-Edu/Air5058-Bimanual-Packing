"""Steps 1-3 with the real perception pipeline (SKU from votes picks the carton)."""
import sys, numpy as np, mujoco, imageio
from sim.world import World
from fsm.context import Ctx, drive
from fsm import skills
from perception.estimator import ItemEstimator, SKU_TO_SIZE
from sim.scene_builder import load_cfg

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
cfg = load_cfg()
w = World(cfg, seed=seed, f1=False, f2=False, render=True)
est = ItemEstimator(cfg)
ctx = Ctx(cfg, est=est, collisions=('--nocol' not in sys.argv))
print(w.ep)
pkt = w.step(None, n=1)
for _ in range(15):
    pkt = w.step(None, n=10); ctx.update(pkt)

def task():
    yield from skills.slide_to_edge(ctx)
    yield from skills.edge_pinch(ctx)
    ctx.est.attach(ctx.ac)
    yield from skills.pivot_pick(ctx)
    if "--rollout" in sys.argv:
        T0 = {s_: ctx.ac.tcp(s_) for s_ in ("left", "right")}
        q0 = {s_: ctx.pkt.q[s_].copy() for s_ in ("left", "right")}
        import mujoco
        from control.ik import _geoms_of, _subtree
        m_ = ctx.ac.model; d_ = mujoco.MjData(m_)
        for c in "AB":
            ctx.ac.ik.set_target_carton(c)
            fn = skills.tilt_path(ctx, c, T0, 30.0, 0.0)
            tr = []
            err, mg = ctx.ac.rollout(q0, fn, n=140, _trace=tr)
            print("ROLLOUT carton", c, "max err mm", round(err * 1000, 1))
            worst = max(tr, key=lambda t: t[1])
            d_.qpos[:] = worst[2]; mujoco.mj_forward(m_, d_)
            allg = {s_: _geoms_of(m_, _subtree(m_, m_.body(f"{s_}/base").id)) for s_ in ("left", "right")}
            tg = [m_.geom("table").id, m_.geom("keepoutA").id, m_.geom("keepoutB").id]
            res = []
            ft = np.zeros(6)
            for s_ in ("left", "right"):
                for gi in allg[s_]:
                    for gj in tg:
                        res.append((mujoco.mj_geomDistance(m_, d_, gi, gj, 0.3, ft), m_.body(m_.geom_bodyid[gi]).name, m_.geom(gj).name))
            for gi in allg["left"]:
                for gj in allg["right"]:
                    res.append((mujoco.mj_geomDistance(m_, d_, gi, gj, 0.3, ft), m_.body(m_.geom_bodyid[gi]).name, m_.body(m_.geom_bodyid[gj]).name))
            res.sort()
            print("   at progress", round(worst[0], 2), "closest:", [(round(r[0], 3), r[1][-12:], r[2][-12:]) for r in res[:4]])
        return
    sku = yield from skills.scan_sku(ctx)
    size = SKU_TO_SIZE[sku]
    carton = {v["size"]: k for k, v in cfg["cartons"].items() if isinstance(v, dict) and "size" in v}[size]
    ctx.log("carton chosen", carton=carton)
    yield from skills.tilt_in(ctx, carton)
    yield from skills.settle_item(ctx, carton)

rend = mujoco.Renderer(w.model, 480, 640)
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
def shot(name, lookat=(0.12, 0.28, -0.15), dist=0.65, az=180, el=-30):
    cam.lookat[:] = lookat; cam.distance = dist; cam.azimuth = az; cam.elevation = el
    rend.update_scene(w.data, camera=cam); imageio.imwrite(f"out/{name}.png", rend.render())
_n = [0]
_prev = {}
def tick(c):
    import mujoco as _m
    cp = w.data.body('cartonB').xpos[:2].copy()
    if 'p' in _prev and np.linalg.norm(cp - _prev['p']) > 0.003 and not _prev.get('done'):
        m_, d_ = w.model, w.data
        print('  CARTON MOVED at t=%.2f step=%s' % (c.t, c.step_name), cp.round(3))
        for i in range(d_.ncon):
            cc = d_.contact[i]; a_, b_ = m_.body(m_.geom_bodyid[cc.geom1]).name, m_.body(m_.geom_bodyid[cc.geom2]).name
            if ('cartonB' in a_ or 'cartonB' in b_) and 'world' not in (a_, b_):
                print('     contact', a_, b_, round(cc.dist, 4))
        _prev['done'] = True
    _prev['p'] = cp
    if c.step_name == "STEP3_TILT_IN":
        _n[0] += 1
        if _n[0] == 220:
            import mujoco as _mj
            m_, d_ = w.model, w.data
            fs = []
            for i in range(d_.ncon):
                cc = d_.contact[i]; f6 = np.zeros(6); _mj.mj_contactForce(m_, d_, i, f6)
                fs.append((float(np.linalg.norm(f6[:3])), m_.body(m_.geom_bodyid[cc.geom1]).name, m_.body(m_.geom_bodyid[cc.geom2]).name, round(cc.dist, 4)))
            fs.sort(reverse=True)
            for f_ in fs[:6]: print("   FORCE", f_)
            for jn in ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint"):
                j_ = m_.joint(f"right/{jn}"); da = j_.dofadr[0]
                print("   TORQUE", jn, "act", round(float(d_.qfrc_actuator[da]), 1), "passive", round(float(d_.qfrc_passive[da]), 1), "constraint", round(float(d_.qfrc_constraint[da]), 1), "bias", round(float(d_.qfrc_bias[da]), 1), "qvel", round(float(d_.qvel[da]), 3), "range", m_.jnt_range[j_.id].round(2))
            for i in range(d_.ncon):
                cc = d_.contact[i]; a_, b_ = m_.body(m_.geom_bodyid[cc.geom1]).name, m_.body(m_.geom_bodyid[cc.geom2]).name
                if (a_.startswith('right') or b_.startswith('right')) and 'g_' not in a_ + b_:
                    print("   RCONTACT", a_, b_, round(cc.dist, 4), "geoms", m_.geom(cc.geom1).name, m_.geom(cc.geom2).name)
            for sd in ("left", "right"):
                print("   DIAG", sd, "q_meas", np.round(c.pkt.q[sd], 3).tolist(), "q_cmd-q_meas", np.round(c.ac.q_cmd[sd] - c.pkt.q[sd], 3).tolist())
        if _n[0] == 180:
            m_, d_ = w.model, w.data
            seen = set()
            for i in range(d_.ncon):
                cc = d_.contact[i]; a_, b_ = m_.body(m_.geom_bodyid[cc.geom1]).name, m_.body(m_.geom_bodyid[cc.geom2]).name
                if (a_, b_) not in seen and 'world' not in (a_,) and cc.dist < 0.002 and ('item' not in (a_, b_) or True):
                    seen.add((a_, b_)); print("   CONTACT", a_, b_, round(cc.dist, 4))
        if _n[0] % 25 == 0:
            d = w.data; R = d.body("item").xmat.reshape(3, 3)
            yawi = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
            print(f"  t={c.t:.1f} item {d.body('item').xpos.round(3)} n {(R@[0,0,1]).round(2)} TCP L {c.ac.tcp('left').translation().round(3)} R {c.ac.tcp('right').translation().round(3)} grip {c.pkt.grip['left']:.2f}/{c.pkt.grip['right']:.2f} cartonA {d.body('cartonA').xpos[:2].round(3)} cartonB {d.body('cartonB').xpos[:2].round(3)} fb {getattr(c.ac,'n_fallback',0)} hold {getattr(c.ac,'n_hold',0)}")
        if _n[0] in (300, 380, 440, 470, 520, 600): shot(f"tilt{_n[0]}", lookat=(0.12, 0.28 if w.ep['size']=='M' else -0.28, -0.2), dist=0.55, az=(-90 if w.ep['size']=='M' else 90), el=-12)
ok = drive(w, ctx, task(), on_tick=tick)
d = w.data
p = d.body("item").xpos; R = d.body("item").xmat.reshape(3, 3)
from eval import ground_truth as gt
for c in "AB":
    ok_, info = gt.item_in_carton(w, c)
    print(" carton", c, ok_, info)
if "--save" in sys.argv:
    import pickle
    pickle.dump(dict(snap=w.get_state(), ep=w.ep, seed=seed), open(f"out/snap_after_step3_seed{seed}.pkl", "wb"))
    print("saved snapshot")

if "--diag" in sys.argv:
    import mujoco as _m
    d_ = w.data; m_ = w.model
    R_ = d_.body("item").xmat.reshape(3, 3)
    print("DIAG item pos", d_.body("item").xpos.round(3), "R rows", R_.round(2).tolist())
    cp_ = d_.body("cartonA").xpos
    print("DIAG cartonA", cp_.round(3), "riser top z", cfg["conveyor"]["z"] + cfg["cartons"]["A"].get("riser", 0))
    for i in range(d_.ncon):
        cc = d_.contact[i]; a_, b_ = m_.body(m_.geom_bodyid[cc.geom1]).name, m_.body(m_.geom_bodyid[cc.geom2]).name
        if "item" in (a_, b_) and cc.dist < 0.002:
            print("DIAG contact", a_, b_, m_.geom(cc.geom1).name, m_.geom(cc.geom2).name, cc.pos.round(3))
