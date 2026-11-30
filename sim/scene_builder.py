"""MjSpec scene builder.  build(cfg, robot_only=False) -> MjSpec.

World frame: z=0 is the table top, +x points away from the robots.
Arms: 'left' at +y, 'right' at -y, UR5e + Robotiq 2F-85 from Menagerie.
robot_only=True builds arms + static geometry only (used by the IK model, so
the controller never needs the full model / object bodies).
"""
import os

import mujoco
import numpy as np
import yaml

from sim.markers import marker_png

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
UR_XML = os.path.join(ROOT, "assets", "universal_robots_ur5e", "ur5e.xml")
GRIP_XML = os.path.join(ROOT, "assets", "robotiq_2f85", "2f85.xml")

BOX = mujoco.mjtGeom.mjGEOM_BOX
CYL = mujoco.mjtGeom.mjGEOM_CYLINDER
PLANE = mujoco.mjtGeom.mjGEOM_PLANE
HINGE = mujoco.mjtJoint.mjJNT_HINGE
SLIDE = mujoco.mjtJoint.mjJNT_SLIDE

HOME_Q = [-0.4629, -1.9502, 1.3604, -0.9811, -1.5708, -2.0337]   # ready: TCP ~ (0.30, +-0.25, 0.32) pointing down


def load_cfg(path=None):
    path = path or os.path.join(ROOT, "config.yaml")
    with open(path) as f:
        return yaml.safe_load(f)


def _arm(side):
    ur = mujoco.MjSpec.from_file(UR_XML)
    grip = mujoco.MjSpec.from_file(GRIP_XML)
    for s_ in (ur, grip):                  # match parent options -> no attach-conflict warnings
        s_.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        s_.option.impratio = 10
    for a in grip.actuators:               # raise 2F-85 force limit (default +-5 N)
        a.forcerange = [-60, 60]
    ur.attach(grip, prefix="g_", site=ur.site("attachment_site"))
    # wrist F/T site at gripper base_mount (child of the flange)
    bm = ur.body("g_base_mount")
    bm.add_site(name="ft", size=[0.005] * 3, pos=[0, 0, 0], group=4)
    # TCP (finger pad centre) on the gripper base
    gb = ur.body("g_base")
    gb.add_site(name="tcp", pos=[0, 0, 0.145], size=[0.004] * 3, group=4)
    for g in ur.geoms:                     # silicone fingertip pads: mu ~ 1.0 on cardboard
        if g.name and "pad" in g.name:
            g.friction = [1.0, 0.01, 0.0005]
    for b in ur.bodies:                    # UR internal gravity compensation (F/T then reads external wrench only)
        b.gravcomp = 1.0
    ur.add_sensor(name="force", type=mujoco.mjtSensor.mjSENS_FORCE,
                  objtype=mujoco.mjtObj.mjOBJ_SITE, objname="ft")
    ur.add_sensor(name="torque", type=mujoco.mjtSensor.mjSENS_TORQUE,
                  objtype=mujoco.mjtObj.mjOBJ_SITE, objname="ft")
    return ur


def _mat(spec, name, rgba=None, tex=None, reflectance=0.0, texrepeat=None):
    m = spec.add_material(name=name)
    if rgba is not None:
        m.rgba = rgba
    m.reflectance = reflectance
    if tex is not None:
        m.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = tex
    if texrepeat is not None:
        m.texrepeat = texrepeat
    return m


def _marker_geom(spec, body, marker_id, half, pos, flip=False, name=None, rgba_mat=None):
    """Thin textured box acting as a printed marker label (no collision)."""
    quat = [0, 1, 0, 0] if flip else [1, 0, 0, 0]
    body.add_geom(name=name, type=BOX, size=[half, half, 0.0003], pos=pos, quat=quat,
                  material=f"mat_m{marker_id}", contype=0, conaffinity=0, mass=0, group=1)


def add_item(spec, size_cls, cfg, pos, yaw, top_id, bottom_id, ballast_mass=0.8):
    """Flat boxed product with a sliding internal ballast. Returns body."""
    hx, hy, hz = cfg["items"][size_cls]["half"]
    item = spec.worldbody.add_body(name="item", pos=pos, quat=[np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
    item.add_freejoint(name="item_free")
    item.add_geom(name="item_box", type=BOX, size=[hx, hy, hz], mass=0.25, rgba=[0.76, 0.6, 0.38, 1],
                  friction=[0.30, 0.005, 0.0001], solref=[0.004, 1], solimp=[0.95, 0.99, 0.001, 0.5, 2],
                  condim=4)
    ball = item.add_body(name="ballast", pos=[0, 0, 0])
    ball.add_joint(name="ballast_slide", type=SLIDE, axis=[0, 1, 0], range=[-0.3 * hy, 0.3 * hy],
                   damping=8.0, armature=0.01)
    ball.add_geom(type=BOX, size=[0.03, 0.03, 0.01], mass=ballast_mass, contype=0, conaffinity=0, group=3)
    _marker_geom(spec, item, top_id, 0.065, [0, 0, hz + 0.0003], name="mk_top")
    _marker_geom(spec, item, bottom_id, 0.065, [0, 0, -hz - 0.0003], flip=True, name="mk_bot")
    return item


def add_carton(spec, name, center, inner, depth, marker_id, marker_majors=None, z0=0.0, major_open_deg=86.0):
    """RSC (FEFCO 0201): majors on +-x walls, minors on +-y ends, open top."""
    ix, iy = inner
    t = 0.004
    c = spec.worldbody.add_body(name=name, pos=[center[0], center[1], z0])
    c.add_freejoint(name=f"{name}_free")
    cardboard = [0.72, 0.55, 0.35, 1]
    kw = dict(rgba=cardboard, friction=[0.5, 0.005, 0.0001], solref=[0.004, 1], condim=3)
    # bottom: low-friction (priority) so the carton slides on the table
    c.add_geom(name=f"{name}_bottom", type=BOX, size=[ix / 2 + t, iy / 2 + t, t / 2], pos=[0, 0, t / 2],
               mass=0.12, priority=2, friction=[0.25, 0.005, 0.0001], rgba=cardboard, solref=[0.004, 1])
    # inner face of the bottom: plain board-on-board friction for the packed item (the low value above is only for
    # the carton sliding on the conveyor)
    c.add_geom(name=f"{name}_liner", type=BOX, size=[ix / 2 - 0.001, iy / 2 - 0.001, 0.0003], pos=[0, 0, t + 0.0001],
               mass=0.001, priority=3, friction=[0.45, 0.005, 0.0001], rgba=cardboard, solref=[0.004, 1])
    for sx in (-1, 1):
        c.add_geom(name=f"{name}_wx{sx}", type=BOX, size=[t / 2, iy / 2 + t, depth / 2],
                   pos=[sx * (ix / 2 + t / 2), 0, depth / 2 + t], mass=0.05, **kw)
    for sy in (-1, 1):
        c.add_geom(name=f"{name}_wy{sy}", type=BOX, size=[ix / 2 + t, t / 2, depth / 2],
                   pos=[0, sy * (iy / 2 + t / 2), depth / 2 + t], mass=0.05, **kw)
    ztop = depth + t
    # majors: hinge on top of the +-x walls, axis y; depth = half of inner width (meet at seam)
    fd = ix / 2
    for sx in (-1, 1):
        fl = c.add_body(name=f"{name}_major{sx}", pos=[sx * (ix / 2 + t), 0, ztop + t + 0.0005])
        # angle 0 = closed (flap horizontal, pointing to the centre); positive = opens upward
        ax = [0, sx, 0]
        fl.add_joint(name=f"{name}_majorj{sx}", type=HINGE, axis=ax, range=[-0.05, 2.2],
                     stiffness=0.25, springref=np.deg2rad(major_open_deg), damping=0.01, armature=0.002)
        fl.add_geom(name=f"{name}_majorg{sx}", type=BOX, size=[fd / 2, iy / 2 - 0.002, t / 2],
                    pos=[-sx * fd / 2, 0, t / 2], mass=0.04, **kw)
        if marker_majors:
            _marker_geom(spec, fl, marker_majors[sx], 0.045, [-sx * fd / 2, 0, t + 0.0003],
                         name=f"{name}_mkmaj{sx}")
    # minors: creased dead-fold hinges, axis x
    for sy in (-1, 1):
        fl = c.add_body(name=f"{name}_minor{sy}", pos=[0, sy * (iy / 2 + t), ztop])
        fl.add_joint(name=f"{name}_minorj{sy}", type=HINGE, axis=[-sy, 0, 0], range=[-0.05, 2.2],
                     frictionloss=0.12, stiffness=0.0, springref=np.deg2rad(90), damping=0.005,
                     armature=0.001)
        fl.add_geom(name=f"{name}_minorg{sy}", type=BOX, size=[ix / 2 - 0.002, fd / 2, t / 2],
                    pos=[0, -sy * fd / 2, t / 2], mass=0.025, **kw)
    # outer tracking tab marker on the robot-side wall
    _marker_geom(spec, c, marker_id, 0.04, [-(ix / 2 + t + 0.0003), 0, depth / 2 + t], name=f"{name}_mk")
    c.geoms[-1].quat = [0.7071, 0, -0.7071, 0]  # face -x
    return c


def add_carton_nest(spec, nm, center, inner, z0, nest):
    """Packing-station nest: low side guides on the +-x walls and the inbound end, plus a pop-up stop gate on the
    outbound end (towards the sealer lane). The gate is a mocap body so the station can lower it for Step 6."""
    h, gap, gt = nest["height"], nest["gap"], nest["t"]
    ix, iy = inner
    wall = 0.004
    ox = ix / 2 + wall + gap + gt / 2               # guide centre offsets from the carton centre
    oy = iy / 2 + wall + gap + gt / 2
    side = 1 if center[1] > 0 else -1               # outbound (sealer lane) end is the |y|-outer end
    kw = dict(type=BOX, rgba=[0.55, 0.57, 0.6, 1], friction=[0.3, 0.005, 0.0001], priority=1)
    for sx in (-1, 1):
        spec.worldbody.add_geom(name=f"guide{nm}_x{sx}", size=[gt / 2, oy + gt / 2, h / 2],
                                pos=[center[0] + sx * ox, center[1], z0 + h / 2], **kw)
    spec.worldbody.add_geom(name=f"guide{nm}_in", size=[ox - gt / 2, gt / 2, h / 2],
                            pos=[center[0], center[1] - side * oy, z0 + h / 2], **kw)
    gate = spec.worldbody.add_body(name=f"gate{nm}", mocap=True, pos=[center[0], center[1] + side * oy, z0 + h / 2])
    gate.add_geom(name=f"gate{nm}_g", size=[ox - gt / 2, gt / 2, h / 2], **{**kw, "rgba": [0.85, 0.55, 0.1, 1]})


def build(cfg=None, robot_only=False, item=None, cartons=True, with_pad=True):
    """Build the world spec. `item` = dict(size, pos, yaw, top_id, bottom_id, ballast)"""
    cfg = cfg or load_cfg()
    spec = mujoco.MjSpec()
    spec.option.timestep = cfg["dt"]
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.compiler.autolimits = True
    spec.compiler.degree = False
    spec.stat.extent = 1.5
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 960
    spec.visual.headlight.ambient = [0.25, 0.25, 0.25]
    spec.visual.headlight.diffuse = [0.25, 0.25, 0.25]
    spec.visual.headlight.specular = [0.0, 0.0, 0.0]

    # ---- materials / floor ----
    spec.add_texture(name="floor_tex", type=mujoco.mjtTexture.mjTEXTURE_2D,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER, rgb1=[0.55, 0.57, 0.6],
                     rgb2=[0.5, 0.52, 0.55], width=256, height=256)
    _mat(spec, "floor_mat", tex="floor_tex", texrepeat=[8, 8], reflectance=0.05)
    spec.add_texture(name="wood_tex", type=mujoco.mjtTexture.mjTEXTURE_2D,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, rgb1=[0.78, 0.7, 0.58], width=64, height=64)
    _mat(spec, "table_mat", rgba=[0.82, 0.76, 0.66, 1], reflectance=0.05)

    for mid in (1, 20, 21, 30, 31, 40, 41, 42, 43):
        tname = f"tex_m{mid}"
        spec.add_texture(name=tname, type=mujoco.mjtTexture.mjTEXTURE_2D, file=marker_png(mid))
        _mat(spec, f"mat_m{mid}", tex=tname)

    wb = spec.worldbody
    wb.add_light(pos=[0.5, 0.3, 2.5], dir=[0, -0.1, -1], diffuse=[0.45, 0.45, 0.45], specular=[0.05, 0.05, 0.05], castshadow=True)
    wb.add_light(pos=[-1.0, 1.0, 2.0], dir=[0.5, -0.5, -1], diffuse=[0.25, 0.25, 0.25], specular=[0.0, 0.0, 0.0], castshadow=False)
    wb.add_geom(name="floor", type=PLANE, size=[5, 5, 0.1], pos=[0, 0, -0.75], material="floor_mat",
                friction=[0.8, 0.005, 0.0001])

    # ---- table (z=0 top; edge_x is the robot-side edge) ----
    T = cfg["table"]
    tl, tw = T["length"], T["width"]
    wb.add_geom(name="table", type=BOX, size=[tl / 2, tw / 2, 0.02],
                pos=[T["edge_x"] + tl / 2, 0, -0.02], material="table_mat",
                friction=[0.30, 0.005, 0.0001], solref=[0.004, 1], priority=1, condim=3)
    for sx in (T["edge_x"] + 0.05, T["edge_x"] + tl - 0.05):
        for sy in (-tw / 2 + 0.05, tw / 2 - 0.05):
            wb.add_geom(type=BOX, size=[0.03, 0.03, 0.35], pos=[sx, sy, -0.40], rgba=[0.3, 0.3, 0.32, 1],
                        contype=0, conaffinity=0)
    # lowered case conveyor in the robot-side well + outbound lanes
    Cv = cfg["conveyor"]
    wb.add_geom(name="conveyor", type=BOX, size=[(Cv["x"][1] - Cv["x"][0]) / 2, Cv["y_half"], 0.02],
                pos=[(Cv["x"][0] + Cv["x"][1]) / 2, 0, Cv["z"] - 0.02], rgba=[0.35, 0.37, 0.4, 1],
                friction=[0.30, 0.005, 0.0001], solref=[0.004, 1], priority=1)
    for sy in (-1, 1):
        wb.add_geom(type=BOX, size=[(Cv["x"][1] - Cv["x"][0]) / 2 - 0.01, 0.05, 0.0004],
                    pos=[(Cv["x"][0] + Cv["x"][1]) / 2, sy * Cv["lane_y"], Cv["z"] + 0.0004],
                    rgba=[0.95, 0.8, 0.1, 1], contype=0, conaffinity=0)
    # robot pedestals
    A = cfg["arms"]
    for side, sy in (("left", 1), ("right", -1)):
        bz = A.get("base_z", 0.0)
        wb.add_geom(name=f"ped_{side}", type=BOX, size=[0.15, 0.15, (0.75 + bz) / 2],
                    pos=[A["base_x"], sy * A["base_y"], bz - (0.75 + bz) / 2], rgba=[0.25, 0.27, 0.3, 1])

    # ---- arms ----
    for side, sy in (("left", 1), ("right", -1)):
        ur = _arm(side)
        fr = wb.add_frame(pos=[A["base_x"], sy * A["base_y"], A.get("base_z", 0.0)], quat=[0, 0, 0, 1])
        spec.attach(ur, prefix=f"{side}/", frame=fr)

    # ---- sensors: cameras ----
    C = cfg["camera"]
    wb.add_camera(name="overhead", pos=C["pos"], quat=[1, 0, 0, 0], fovy=C["fovy"])
    S = cfg["scanner"]
    wb.add_camera(name="scanner", pos=S["pos"], xyaxes=[0, -1, 0, 0, 0, 1], fovy=40)
    # cosmetic viewer camera
    wb.add_camera(name="view", pos=[-0.9, -1.3, 1.1], xyaxes=[0.8, -0.6, 0, 0.25, 0.33, 0.9], fovy=50)

    if robot_only:
        # known static keep-out volumes for the planner: cartons (floor to rim + open flaps)
        cl = cfg["cartons"]["clearance"]
        for nm in ("A", "B"):
            cc = cfg["cartons"][nm]
            hx, hy, hz = cfg["items"][cc["size"]]["half"]
            depth = 2 * hz + 0.042
            fd = hx + cl / 2                                   # flap depth = half the inner width
            z0 = cfg["conveyor"]["z"] + cc.get("riser", 0.0)
            rim = z0 + 0.006 + depth
            a = np.deg2rad(min(cfg["cartons"].get("major_open_deg", 86.0), 126.0))   # hinge limit 2.2 rad
            out = fd * max(0.0, -np.cos(a))                    # outward lean of the open majors
            top = rim + fd * np.sin(a) + 0.01                  # body + open majors
            wb.add_geom(name=f"keepout{nm}", type=BOX, size=[hx + cl / 2 + 0.02 + out, hy + cl / 2 + 0.02, (top - z0) / 2],
                        pos=[cc["center"][0], cc["center"][1], (top + z0) / 2], rgba=[1, 0, 0, 0.1], group=5)
            mtop = rim + fd + 0.01                             # minors stand ~vertical at the +-y ends
            for sy in (-1, 1):
                wb.add_geom(name=f"keepout{nm}_m{sy}", type=BOX, size=[hx + cl / 2 + 0.02, 0.02, (mtop - rim) / 2],
                            pos=[cc["center"][0], cc["center"][1] + sy * (hy + cl / 2), (mtop + rim) / 2],
                            rgba=[1, 0, 0, 0.1], group=5)
        return spec

    # ---- objects ----
    if item is not None:
        add_item(spec, item["size"], cfg, item["pos"], item["yaw"], item["top_id"], item["bottom_id"],
                 item.get("ballast_mass", 0.8))
    if cartons:
        cl = cfg["cartons"]["clearance"]
        for nm, ids in (("A", {-1: 40, 1: 41}), ("B", {-1: 42, 1: 43})):
            cc = cfg["cartons"][nm]
            hx, hy, hz = cfg["items"][cc["size"]]["half"]
            inner = (2 * hx + cl, 2 * hy + cl)
            depth = 2 * hz + 0.030 + 0.012
            rz = cc.get("riser", 0.0)
            if rz > 0:   # carton riser block (pallet / lift table) under this carton
                spec.worldbody.add_geom(name=f"riser{nm}", type=BOX, size=[inner[0] / 2 + 0.03, inner[1] / 2 + 0.03, rz / 2],
                                        pos=[cc["center"][0], cc["center"][1], cfg["conveyor"]["z"] + rz / 2],
                                        rgba=[0.3, 0.32, 0.36, 1], friction=[0.3, 0.005, 0.0001], priority=1)
            z0 = cfg["conveyor"]["z"] + rz
            add_carton(spec, f"carton{nm}", cc["center"], inner, depth, cc["id"], ids, z0=z0 + 0.002,
                       major_open_deg=cfg["cartons"].get("major_open_deg", 86.0))
            add_carton_nest(spec, nm, cc["center"], inner, z0, cfg["cartons"]["nest"])
    if with_pad:
        px, py = cfg["pad_dispenser"]
        for nm, sy in (("pad_left", 1), ("pad_right", -1)):
            pad = spec.worldbody.add_body(name=nm, pos=[px, sy * abs(py), 0.015])
            pad.add_freejoint(name=f"{nm}_free")
            pad.add_geom(name=f"{nm}_g", type=BOX, size=[0.06, 0.035, 0.015], mass=0.03,
                         rgba=[0.15, 0.7, 0.25, 1], friction=[0.8, 0.005, 0.0001],
                         solref=[0.04, 1.3], solimp=[0.6, 0.95, 0.02, 0.5, 2])
    return spec


def compile_model(**kw):
    spec = build(**kw)
    return spec.compile(), spec


if __name__ == "__main__":
    m, _ = compile_model(item=dict(size="S", pos=[0.45, 0, 0.0325], yaw=0.0, top_id=1, bottom_id=20))
    print("nq", m.nq, "nv", m.nv, "nbody", m.nbody, "nu", m.nu)
