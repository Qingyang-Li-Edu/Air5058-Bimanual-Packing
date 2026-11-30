"""The ONLY module that reads object ground truth (scoring + error curves). Controller code never imports it."""
import numpy as np


def item_pose(world):
    d = world.data
    return d.body("item").xpos.copy(), d.body("item").xmat.reshape(3, 3).copy()


def carton_pose(world, name):
    d = world.data
    return d.body(f"carton{name}").xpos.copy(), d.body(f"carton{name}").xmat.reshape(3, 3).copy()


def item_in_carton(world, name):
    """Item resting flat inside the carton's inner box and below the rim."""
    from fsm.skills import carton_geom
    g = carton_geom(world.cfg, name)
    p, R = item_pose(world)
    cp, cR = carton_pose(world, name)
    rel = cR.T @ (p - cp)                       # item centre in the carton frame
    hx, hy, hz = world.cfg["items"][world.ep["size"]]["half"]
    flat = abs(R[2, 2]) > 0.95
    Rr = cR.T @ R                                # item orientation in the carton frame
    ext_x = abs(Rr[0, 0]) * hx + abs(Rr[0, 1]) * hy + abs(Rr[0, 2]) * hz
    ext_y = abs(Rr[1, 0]) * hx + abs(Rr[1, 1]) * hy + abs(Rr[1, 2]) * hz
    inside = (abs(rel[0]) + ext_x <= g["ix"] / 2 + 0.015) and (abs(rel[1]) + ext_y <= g["iy"] / 2 + 0.015)
    below_rim = rel[2] + hz < g["depth"] + 0.004 + 0.004
    return bool(flat and inside and below_rim), dict(rel=rel.round(3).tolist(), flat=bool(flat), inside=bool(inside),
                                                      below_rim=bool(below_rim), ext=[round(float(ext_x),3), round(float(ext_y),3)], ig=[round(g['ix'],3), round(g['iy'],3)], carton_shift=(cp[:2] - np.array(g["center"])).round(3).tolist())


def carton_sealed(world, name):
    """Step 5-6 outcome: the station taped the carton in the sealer lane with both majors closed, and the item and
    the void-fill pad are still inside it. Returns (ok, info)."""
    from fsm.skills import carton_geom
    g = carton_geom(world.cfg, name)
    d = world.data
    cp, _ = carton_pose(world, name)
    lane = g["side"] * world.cfg["conveyor"]["lane_y"]
    majors = [float(np.degrees(d.joint(f"carton{name}_majorj{sx}").qpos[0])) for sx in (-1, 1)]
    minors = [float(np.degrees(d.joint(f"carton{name}_minorj{sy}").qpos[0])) for sy in (-1, 1)]
    in_lane = abs(cp[1] - lane) < 0.05
    closed = max(abs(a) for a in majors) < 10.0 and max(abs(a) for a in minors) < 10.0
    contents = item_in_carton(world, name)[0] and pad_on_item(world, name)
    return bool(world.sealed and in_lane and closed and contents), dict(
        sealed=bool(world.sealed), in_lane=bool(in_lane), closed=bool(closed), contents=bool(contents),
        y=round(float(cp[1]), 3), majors=[round(a, 1) for a in majors])


def pad_on_item(world, name):
    """Void-fill pad rests on top of the item, inside the carton footprint."""
    from fsm.skills import carton_geom
    g = carton_geom(world.cfg, name)
    d = world.data
    pp = d.body("pad_left" if g["side"] > 0 else "pad_right").xpos
    cp, cR = carton_pose(world, name)
    rel = cR.T @ (pp - cp)
    ip, _ = item_pose(world)
    inside = abs(rel[0]) < g["ix"] / 2 and abs(rel[1]) < g["iy"] / 2
    above_item = pp[2] > ip[2] + 0.005 and pp[2] < ip[2] + 0.08
    return bool(inside and above_item)
