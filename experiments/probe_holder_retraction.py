"""Measure flap motion and guide contact with both arms held at HOME."""
import argparse

import mujoco
import numpy as np

from sim.world import World


def probe(carton):
    world = World(seed=0, f1=False, f2=False, render=False)
    model, data = world.model, world.data
    cmd = {**world.cmd, "station": {"feed_carton": carton}}
    for request, status in (({}, "carton_at_prestation"), ({"carton_advance": "go"}, "carton_at_station")):
        cmd["station"].update(request)
        for _ in range(1000):
            if world.step(cmd).station[status]:
                break
        else:
            raise RuntimeError(f"{carton}: {status} timeout")
    for _ in range(25):
        world.step(cmd)

    layout = [(kind, side) for kind in ("major", "minor") for side in (-1, 1)]
    names = [f"{kind}{side}" for kind, side in layout]
    joints = [world.flaps[f"carton{carton}_{kind}j{side}"] for kind, side in layout]
    guides = [model.geom(f"holder_{name}").id for name in names]
    flaps = [model.geom(f"carton{carton}_{kind}g{side}").id for kind, side in layout]
    pair_index = {frozenset((guide, flap)): i for i, (guide, flap) in enumerate(zip(guides, flaps))}
    qpos = [joint["qadr"] for joint in joints]
    qvel = [joint["dof"] for joint in joints]
    force = np.zeros(6)
    peak = np.zeros(4)
    last_contact = {}
    gaps = np.zeros(4, dtype=int)
    arm_pairs = set()
    upright_s = world.cfg["line"]["holders"]["upright_s"]
    clear_at = None
    start = data.time
    cmd["station"]["holders"] = "retracted"
    ticks_per_sample = round(0.02 / world.dt)
    print(f"Carton {carton}, flap order: {names}")
    for tick in range(round(2.5 / world.dt) + 1):
        if tick:
            world.step(cmd, n=1)
        contact = np.zeros(4)
        for ci in range(data.ncon):
            geom_ids = data.contact[ci].geom
            pair = pair_index.get(frozenset(geom_ids))
            if pair is not None:
                mujoco.mj_contactForce(model, data, ci, force)
                contact[pair] += force[0]
            elif any(g in guides or g in flaps for g in geom_ids):
                pair_names = tuple(sorted(model.geom(int(g)).name for g in geom_ids))
                if any(name.startswith(("left/", "right/")) for name in pair_names):
                    arm_pairs.add(pair_names)
        elapsed = data.time - start
        deg = np.degrees(data.qpos[qpos])
        speed = np.abs(np.degrees(data.qvel[qvel]))
        peak = np.maximum(peak, speed)
        for i in range(4):
            if contact[i] > 0:
                last_contact[names[i]] = (round(elapsed, 3), round(float(deg[i]), 2))
            elif elapsed <= upright_s + 1e-8:
                gaps[i] += 1
        clear = world.status()["holders_clear"]
        if clear and clear_at is None:
            clear_at = round(elapsed, 3)
        if tick % ticks_per_sample == 0:
            print(f"{elapsed:5.2f} deg={deg.round(3).tolist()} deg/s={speed.round(3).tolist()} "
                  f"guide_N={contact.round(4).tolist()} clear={clear}")
    print(f"{carton} peak_deg_s={peak.round(3).tolist()} last_contact_s_deg={last_contact} "
          f"upright_missing_physics_ticks={gaps.tolist()} holders_clear_s={clear_at} arm_pairs={sorted(arm_pairs)}")
    world.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("carton", choices=("A", "B"))
    probe(parser.parse_args().carton)
