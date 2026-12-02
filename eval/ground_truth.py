"""The ONLY module that reads object ground truth (scoring and error curves). Controller code never imports it.

Success (PLAN.md section 7) = correct_carton AND bottom_cushion_in AND item_seated AND item_intact AND
top_cushion_in AND sealed AND carton_at_exit.
"""
import numpy as np

from sim.scene_builder import carton_dims

CARTON_FOR = {"PLATE": "A", "VASE": "B"}


def item_pose(world):
    d = world.data
    return d.body("item").xpos.copy(), d.body("item").xmat.reshape(3, 3).copy()


def body_in_carton(world, body, c):
    """Body origin `body` in carton c's frame and whether it lies inside the carton's inner volume."""
    d, dim = world.data, carton_dims(world.cfg, c)
    cp, cR = d.body(f"carton{c}").xpos, d.body(f"carton{c}").xmat.reshape(3, 3)
    rel = cR.T @ (d.body(body).xpos - cp)
    inside = abs(rel[0]) < dim["ix"] / 2 and abs(rel[1]) < dim["iy"] / 2 and dim["t"] - 0.005 < rel[2] < dim["ztop"]
    return rel, bool(inside)


def item_seated(world, c):
    """PLATE standing on its long edge in the bottom slot (plate normal along the carton x axis); VASE upright."""
    _, R = item_pose(world)
    cR = world.data.body(f"carton{c}").xmat.reshape(3, 3)
    Rr = cR.T @ R
    rel, inside = body_in_carton(world, "item", c)
    if world.kind == "PLATE":
        upright = abs(Rr[0, 2]) > np.cos(np.radians(10))             # plate normal (local z) along carton x
    else:
        upright = Rr[2, 2] > np.cos(np.radians(10))                    # vase axis vertical
    return bool(inside and upright), dict(rel=rel.round(3).tolist(), upright=bool(upright))


def item_intact(world):
    """Peak windowed contact force on the item, in units of its weight, below crack.g_crack."""
    weight = world.ep["mass"] * 9.81
    g = world.item_force_peak / weight
    limit = world.cfg["crack"]["g_crack"]
    return bool(g < limit), dict(peak_N=round(world.item_force_peak, 1), peak_g=round(g, 2),
                                g_crack=limit, F_crack=limit * weight, peak_t=world.item_force_peak_t)


def score(world):
    """Full-task outcome from ground truth. Returns (success, info)."""
    want = CARTON_FOR[world.kind]
    c = world.active
    info = dict(kind=world.kind, carton=c, correct_carton=c == want,
                carton_at_exit=world.status()["carton_at_exit"])
    if c is None:
        return False, info
    bot = body_in_carton(world, f"cushion_bottom{c}", c)
    top = body_in_carton(world, f"cushion_top{c}", c)
    ip = world.data.body("item").xpos
    seated, sinfo = item_seated(world, c)
    intact, iinfo = item_intact(world)
    info.update(
        bottom_cushion_in=bot[1] and world.data.body(f"cushion_bottom{c}").xpos[2] < ip[2],
        item_seated=seated, seat=sinfo, item_intact=intact, force=iinfo,
        top_cushion_in=top[1] and world.data.body(f"cushion_top{c}").xpos[2] > world.data.body(f"cushion_bottom{c}").xpos[2] + 0.05,
        sealed=world.taped,
        robot_contact=dict(world.robot_contact, peak_N=round(world.robot_contact["peak_N"], 1)),
        carton_y=round(float(world.data.body(f"carton{c}").xpos[1]), 3))
    ok = all(info[k] for k in ("correct_carton", "bottom_cushion_in", "item_seated", "item_intact", "top_cushion_in",
                               "sealed", "carton_at_exit"))
    return bool(ok), info
