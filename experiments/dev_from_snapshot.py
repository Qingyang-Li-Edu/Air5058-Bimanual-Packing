"""Develop the later steps from a saved post-Step-4 world (`python -m experiments.dev_run SEED --save` makes it).

    python -m experiments.dev_from_snapshot 204 flaps          # Step 5 only
    python -m experiments.dev_from_snapshot 204 flaps push     # Steps 5-6
    python -m experiments.dev_from_snapshot 204 flaps --shots  # also save top-view frames to out/

Ground-truth flap angles / carton pose are printed for diagnosis only; the controller never sees them.
"""
import argparse
import pickle

import imageio
import mujoco
import numpy as np

from eval import ground_truth as gt
from fsm import skills
from fsm.context import Ctx, drive
from perception.estimator import ItemEstimator
from sim.scene_builder import load_cfg
from sim.world import World


def flap_deg(w, c):
    d = w.data
    deg = lambda j: round(float(np.degrees(d.joint(j).qpos[0])), 1)  # noqa: E731
    return dict(minors=[deg(f"carton{c}_minorj{s}") for s in (-1, 1)], majors=[deg(f"carton{c}_majorj{s}") for s in (-1, 1)])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("seed", type=int)
    ap.add_argument("steps", nargs="+", choices=["flaps", "push"])
    ap.add_argument("--shots", action="store_true")
    ap.add_argument("--rock", type=float, nargs=2, metavar=("T0", "T1"), help="trace carton height/pitch + finger forces between two sim times")
    ap.add_argument("--shove", action="store_true", help="print who touches the carton when it first moves > 1 cm")
    ap.add_argument("--jam", action="store_true", help="dump the contacts of an arm the first time it feels > 100 N")
    ap.add_argument("--contacts", action="store_true", help="print the contacts of a major flap when it lifts in Step 6")
    a = ap.parse_args()

    cfg = load_cfg()
    snap = pickle.load(open(f"out/snap_after_step4_seed{a.seed}.pkl", "rb"))
    w = World(cfg, seed=a.seed, f1=False, f2=False, render=True)
    w.set_state(snap["snap"])
    est = ItemEstimator(cfg)
    est.size_foot = w.ep["size"]
    ctx = Ctx(cfg, est=est)
    carton = "B" if w.ep["size"] == "M" else "A"
    last = {"img": None}
    base_update = ctx.update

    def update(pkt):
        if pkt.overhead is not None:
            last["img"] = pkt.overhead
        base_update(pkt)
    ctx.update = update
    base_log = ctx.log

    def log(msg, **kw):
        base_log(msg, **kw)
        if msg == "carton estimate" and last["img"] is not None:        # the frame the estimate came from
            imageio.imwrite(f"out/overhead_seed{a.seed}_estimate.png", last["img"])
    ctx.log = log
    for _ in range(3):
        ctx.update(w.step(w.cmd, n=10))
    ctx.ac.q_cmd = {s: ctx.pkt.q[s].copy() for s in ("left", "right")}
    c0 = gt.carton_pose(w, carton)[0][:2].copy()
    print("start flaps", flap_deg(w, carton))

    rend = mujoco.Renderer(w.model, 480, 640) if a.shots else None
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    tick = [0]

    reported = set()
    jammed = set()
    shoved = [False]

    def on_tick(c):
        tick[0] += 1
        if a.rock and a.rock[0] <= c.t <= a.rock[1] and tick[0] % 5 == 0:
            cpos, cR = gt.carton_pose(w, carton)
            pitch = np.degrees(np.arctan2(cR[2, 1], cR[2, 2]))            # rotation about the carton's x axis
            fr, fl = c.ac.env_force("right"), c.ac.env_force("left")
            print(f"   ROCK t={c.t:.2f} carton z {cpos[2]:.3f} y {cpos[1]:.3f} pitch {pitch:5.1f} | right tcp {c.ac.tcp('right').translation().round(3)} "
                  f"F {np.round(fr, 0)} | left tcp {c.ac.tcp('left').translation().round(3)} F {np.round(fl, 0)} | minors "
                  f"{[round(float(np.degrees(w.data.joint(f'carton{carton}_minorj{s}').qpos[0])), 0) for s in (-1, 1)]}")
        if a.shove and not shoved[0] and np.linalg.norm(gt.carton_pose(w, carton)[0][:2] - c0) > 0.01:
            shoved[0] = True
            m, d = w.model, w.data
            cpos, _ = gt.carton_pose(w, carton)
            print(f"   SHOVE t={c.t:.2f} {c.step_name} carton at {cpos.round(3)} shift {np.round(cpos[:2] - c0, 3)}")
            for i in range(d.ncon):
                cc = d.contact[i]
                b1, b2 = m.body(m.geom_bodyid[cc.geom1]).name, m.body(m.geom_bodyid[cc.geom2]).name
                if (b1.startswith(f"carton{carton}")) != (b2.startswith(f"carton{carton}")) and cc.dist < 0.002:
                    print("      ", m.geom(cc.geom1).name or b1, "|", m.geom(cc.geom2).name or b2, "pos", np.round(cc.pos, 3))
        if a.jam:
            m, d = w.model, w.data
            for s in ("left", "right"):
                if s not in jammed and np.linalg.norm(c.ac.env_force(s)) > 100.0:
                    jammed.add(s)
                    print(f"   JAM {s} t={c.t:.2f} {c.step_name} F={np.linalg.norm(c.ac.env_force(s)):.0f} N tcp={c.ac.tcp(s).translation().round(3)}")
                    for gname in (f"carton{carton}_minorg-1", f"carton{carton}_minorg1", f"carton{carton}_majorg-1", f"carton{carton}_majorg1"):
                        gid = m.geom(gname).id
                        ctr, R, sz = d.geom_xpos[gid], d.geom_xmat[gid].reshape(3, 3), m.geom_size[gid]
                        corners = [ctr + R @ np.array([sx * sz[0], sy * sz[1], sz[2]]) for sx in (-1, 1) for sy in (-1, 1)]
                        print(f"       GT {gname}: centre {ctr.round(3)} lowest-y/highest-y corner {min(corners, key=lambda p: p[1]).round(3)} {max(corners, key=lambda p: p[1]).round(3)}")
                    for i in range(d.ncon):
                        cc = d.contact[i]
                        b1, b2 = m.body(m.geom_bodyid[cc.geom1]).name, m.body(m.geom_bodyid[cc.geom2]).name
                        if (b1.startswith(s + "/") != b2.startswith(s + "/")) and cc.dist < 0.001:
                            print("      ", b1, "|", b2, "pos", np.round(cc.pos, 3))
        if a.contacts and c.step_name.startswith("STEP6"):
            m, d = w.model, w.data
            for sx in (-1, 1):
                if sx not in reported and abs(np.degrees(d.joint(f"carton{carton}_majorj{sx}").qpos[0])) > 8.0:
                    reported.add(sx)
                    bid = m.body(f"carton{carton}_major{sx}").id
                    print(f"   major {sx} lifted at t={c.t:.2f}; contacts:")
                    for i in range(d.ncon):
                        cc = d.contact[i]
                        b1, b2 = m.geom_bodyid[cc.geom1], m.geom_bodyid[cc.geom2]
                        if bid in (b1, b2):
                            print("      ", m.geom(cc.geom1).name or m.body(b1).name, "|", m.geom(cc.geom2).name or m.body(b2).name,
                                  "dist", round(cc.dist, 4), "pos", np.round(cc.pos, 3))
                    print("      holder tcp", c.ac.tcp("left").translation().round(3), c.ac.tcp("right").translation().round(3),
                          "carton", np.round(d.body(f"carton{carton}").xpos, 3))
        if tick[0] % 100 == 0:
            print(f"   t={c.t:6.1f} {c.step_name:14s} flaps {flap_deg(w, carton)} carton shift "
                  f"{np.round(gt.carton_pose(w, carton)[0][:2] - c0, 3).tolist()} yaw "
                  f"{np.degrees(np.arctan2(gt.carton_pose(w, carton)[1][1, 0], gt.carton_pose(w, carton)[1][0, 0])):.1f}")
            if rend is not None:
                cam.lookat[:] = [*c0, -0.2]
                cam.distance, cam.azimuth, cam.elevation = 0.9, 180, -50
                rend.update_scene(w.data, camera=cam)
                imageio.imwrite(f"out/s5_{tick[0] // 100:03d}.png", rend.render())

    def task():
        folded = yield from skills.fold_flaps(ctx, carton, lambda: last["img"])
        if "push" in a.steps:
            ok = yield from skills.hold_and_push(ctx, carton, lambda: last["img"], folded)
            print("controller says sealed:", ok)

    try:
        ok = drive(w, ctx, task(), on_tick=on_tick)
    except Exception as e:          # report the state anyway
        ok = False
        print("EXC", type(e).__name__, e)
    if last["img"] is not None:
        imageio.imwrite(f"out/overhead_seed{a.seed}.png", last["img"])
    print("world: sealed", w.sealed, "station", w.station)
    print("done", ok, "flaps", flap_deg(w, carton), "carton shift",
          np.round(gt.carton_pose(w, carton)[0][:2] - c0, 3).tolist(), "item ok", gt.item_in_carton(w, carton)[0])


if __name__ == "__main__":
    main()
