"""MjSpec scene builder for the v1.0 cell.  build(cfg, product=..., robot_only=False) -> MjSpec.

World frame: z=0 is the table top, +x points away from the robots, left arm at +y.
Layout (PLAN_v1.md section 2): infeed belt along -x on the bench, carton line along +y in front of the robots
(case erector -> packing station at y=0 -> flap hold-down rails -> case sealer), EPE cushion bins on both sides.

robot_only=True builds the arms plus the static cell (no products, cartons or cushions) and the planner's keep-out
volumes of the packing station; the controller's kinematic model is built from it.
"""
import os

import mujoco
import numpy as np
import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
UR_XML = os.path.join(ROOT, "assets", "universal_robots_ur5e", "ur5e.xml")
GRIP_XML = os.path.join(ROOT, "assets", "robotiq_2f85", "2f85.xml")

BOX = mujoco.mjtGeom.mjGEOM_BOX
CYL = mujoco.mjtGeom.mjGEOM_CYLINDER
CAPSULE = mujoco.mjtGeom.mjGEOM_CAPSULE
ELL = mujoco.mjtGeom.mjGEOM_ELLIPSOID
SPH = mujoco.mjtGeom.mjGEOM_SPHERE
PLANE = mujoco.mjtGeom.mjGEOM_PLANE
HINGE = mujoco.mjtJoint.mjJNT_HINGE

HOME_Q = [-0.4629, -1.9502, 1.3604, -0.9811, -1.5708, -2.0337]
HARD = dict(solref=[0.004, 1])                 # ceramic / steel / board contact
CERAMIC_COM_FRACTION = 0.3                     # share of the item mass carried by the eccentric CoM body


def load_cfg(path=None):
    path = path or os.path.join(ROOT, "config.yaml")
    with open(path) as f:
        return yaml.safe_load(f)


def quat_z(deg):
    a = np.radians(deg) / 2
    return [np.cos(a), 0, 0, np.sin(a)]


def smoothstep(u):
    return u * u * (3 - 2 * u)


def _lookat(pos, target, up=(0, 0, 1)):
    z = np.asarray(pos, float) - np.asarray(target, float)
    z /= np.linalg.norm(z)
    x = np.cross(up, z); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return list(x) + list(y)


# ----------------------------------------------------------------------------------------------- robots
def _arm():
    ur = mujoco.MjSpec.from_file(UR_XML)
    grip = mujoco.MjSpec.from_file(GRIP_XML)
    for s_ in (ur, grip):                  # match parent options -> no attach-conflict warnings
        s_.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        s_.option.impratio = 10
    for a in grip.actuators:               # raise the 2F-85 tendon force limit (default +-5 N)
        a.forcerange = [-60, 60]
    # UR controller compensates the gravity of its own links only; the tool weight shows up on the wrist F/T
    # and is removed by the controller from the known tool mass and the flange orientation.
    for b in ur.bodies:
        b.gravcomp = 1.0
    ur.attach(grip, prefix="g_", site=ur.site("attachment_site"))
    bm = ur.body("g_base_mount")
    bm.add_site(name="ft", size=[0.005] * 3, pos=[0, 0, 0], group=4)
    ur.body("g_base").add_site(name="tcp", pos=[0, 0, 0.145], size=[0.004] * 3, group=4)
    for g in ur.geoms:                     # silicone fingertip pads
        if g.name and "pad" in g.name:
            g.friction = [1.0, 0.01, 0.0005]
    ur.add_sensor(name="force", type=mujoco.mjtSensor.mjSENS_FORCE, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="ft")
    ur.add_sensor(name="torque", type=mujoco.mjtSensor.mjSENS_TORQUE, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="ft")
    return ur


def _mat(spec, name, rgba, reflectance=0.0, tex=None, texrepeat=None):
    m = spec.add_material(name=name)
    m.rgba = rgba
    m.reflectance = reflectance
    if tex is not None:
        m.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = tex
    if texrepeat is not None:
        m.texrepeat = texrepeat
    return m


def _materials(spec):
    spec.add_texture(name="floor_tex", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.55, 0.57, 0.6], rgb2=[0.5, 0.52, 0.55], width=256, height=256)
    _mat(spec, "floor", [1, 1, 1, 1], 0.05, tex="floor_tex", texrepeat=[8, 8])
    _mat(spec, "bench", [0.82, 0.76, 0.66, 1], 0.05)
    _mat(spec, "belt", [0.16, 0.17, 0.18, 1], 0.02)
    _mat(spec, "roller", [0.62, 0.64, 0.67, 1], 0.3)
    _mat(spec, "steel", [0.45, 0.47, 0.5, 1], 0.2)
    _mat(spec, "frame", [0.25, 0.27, 0.3, 1], 0.1)
    _mat(spec, "safety", [0.9, 0.6, 0.1, 1], 0.1)
    _mat(spec, "board", [0.72, 0.55, 0.35, 1], 0.0)
    _mat(spec, "epe", [0.93, 0.72, 0.78, 1], 0.0)        # anti-static pink EPE
    _mat(spec, "plate", [0.96, 0.96, 0.94, 1], 0.4)      # white glazed ceramic
    _mat(spec, "vase", [0.55, 0.75, 0.72, 1], 0.4)       # celadon glaze


# ----------------------------------------------------------------------------------------------- products
def _com_body(parent, mass, offset, z):
    """Fixed eccentric mass (uneven wall thickness / glaze build-up); no collision, no joint."""
    b = parent.add_body(name="item_com", pos=[offset[0], offset[1], z])
    b.add_geom(type=SPH, size=[0.008], mass=CERAMIC_COM_FRACTION * mass, contype=0, conaffinity=0, group=3)


def add_product(spec, cfg, kind, pos, yaw_deg, mass, com):
    """PLATE or VASE as body 'item' with a free joint. `com` = in-plane offset (m) of the item's centre of mass."""
    it = cfg["items"][kind]
    body = spec.worldbody.add_body(name="item", pos=pos, quat=quat_z(yaw_deg))
    body.add_freejoint(name="item_free")
    m_shell = (1 - CERAMIC_COM_FRACTION) * mass
    kw = dict(material=kind.lower(), friction=[it["mu"], 0.005, 0.0001], condim=4, priority=2, **HARD)
    r_com = np.asarray(com, float) / CERAMIC_COM_FRACTION      # where the eccentric mass sits for that CoM shift
    if kind == "PLATE":
        sx, sy, sz = it["size"]
        body.add_geom(name="item_g0", type=BOX, size=[sx / 2, sy / 2, sz / 2], mass=m_shell, **kw)
        _com_body(body, mass, r_com, 0.0)
    elif kind == "VASE":
        zb0, zb1 = it["belly_z"]
        zn0, zn1 = it["neck_z"]
        parts = [(CYL, [it["base_r"], zb0 / 2], zb0 / 2, 0.15),
                 (ELL, [it["belly_r"], it["belly_r"], (zb1 - zb0) / 2], (zb0 + zb1) / 2, 0.60),
                 (CYL, [it["neck_r"], (zn1 - zn0) / 2], (zn0 + zn1) / 2, 0.17),
                 (CYL, [it["lip_r"], (it["height"] - zn1) / 2], (zn1 + it["height"]) / 2, 0.08)]
        for i, (typ, size, z, share) in enumerate(parts):
            body.add_geom(name=f"item_g{i}", type=typ, size=size, pos=[0, 0, z], mass=share * m_shell, **kw)
        _com_body(body, mass, r_com, 0.05)
    else:
        raise ValueError(kind)
    return body


def product_rest_z(cfg, kind):
    """Height of the item body origin above the surface it stands on."""
    return cfg["items"]["PLATE"]["size"][2] / 2 if kind == "PLATE" else 0.0


# ----------------------------------------------------------------------------------------------- EPE cushions
def cushion_boxes(cfg, carton, role):
    """Solid boxes (centre, half-size) in the cushion frame (z=0 bottom, local y = carton y) for the EPE insert of
    `carton` ('A' | 'B') and `role` ('bottom' | 'top'). The insert is a slab with the product's cut-out and two finger
    pockets either side of a grasp web, so a parallel gripper picks it from above without reaching outside it."""
    C = cfg["cushions"]
    T = C["thickness"]
    ix, iy, _ = cfg["cartons"][carton]["inner"]
    gap = C["wall_clearance"]
    fx, fy = ix - 2 * gap, iy - 2 * gap
    w = C["web"]
    wx, wy = w[carton][role]
    if w[carton]["close"] == "y":
        cuts = [(wx - w["len"] / 2, wx + w["len"] / 2, wy + sgn * w["half"], wy + sgn * (w["half"] + w["pocket"]),
                 T - w["depth"], T) for sgn in (-1, 1)]
    else:
        cuts = [(wx + sgn * w["half"], wx + sgn * (w["half"] + w["pocket"]), wy - w["len"] / 2, wy + w["len"] / 2,
                 T - w["depth"], T) for sgn in (-1, 1)]
    if carton == "A":                       # U slot for the plate standing on its long edge
        plate = cfg["items"]["PLATE"]["size"]
        sw, sl, sd = plate[2] + 0.024, plate[1] + 0.03, T - 0.005       # slot: +-12 mm across (a plate yawed 5 deg spans
                                                                         # +-10 mm), +-15 mm along the plate
        cuts.append((-sw / 2, sw / 2, -sl / 2, sl / 2, *((T - sd, T) if role == "bottom" else (0.0, sd))))
    elif role == "bottom":                  # locating recess for the vase foot
        r = cfg["items"]["VASE"]["base_r"] + 0.008          # recess for the foot, 8 mm of play for the descent
        cuts.append((-r, r, -r, r, 0.01, T))
    else:                                   # neck hole of the top cushion
        r = cfg["items"]["VASE"]["lip_r"] + C["vase_lip_clearance"]
        cuts.append((-r, r, -r, r, 0.0, T))
    cuts = [(min(a, b), max(a, b), min(c, d), max(c, d), e, f) for a, b, c, d, e, f in cuts]
    xs = sorted({-fx / 2, fx / 2, *[v for c in cuts for v in c[:2]]})
    ys = sorted({-fy / 2, fy / 2, *[v for c in cuts for v in c[2:4]]})
    cells = {}
    for i in range(len(xs) - 1):
        for j in range(len(ys) - 1):
            xm, ym = (xs[i] + xs[i + 1]) / 2, (ys[j] + ys[j + 1]) / 2
            removed = [(c[4], c[5]) for c in cuts if c[0] < xm < c[1] and c[2] < ym < c[3]]
            solid, z = [], 0.0
            for z0, z1 in sorted(removed):
                if z0 > z:
                    solid.append((z, z0))
                z = max(z, z1)
            if z < T:
                solid.append((z, T))
            cells[i, j] = tuple(solid)
    boxes = []
    for i in range(len(xs) - 1):            # merge runs of equal cells along y
        j = 0
        while j < len(ys) - 1:
            k = j
            while k + 1 < len(ys) - 1 and cells[i, k + 1] == cells[i, j]:
                k += 1
            for z0, z1 in cells[i, j]:
                boxes.append(([(xs[i] + xs[i + 1]) / 2, (ys[j] + ys[k + 1]) / 2, (z0 + z1) / 2],
                              [(xs[i + 1] - xs[i]) / 2, (ys[k + 1] - ys[j]) / 2, (z1 - z0) / 2]))
            j = k + 1
    return boxes


def bin_pose(cfg, carton, role):
    """Bin slot (x, y, yaw_deg) of an insert: bottoms on the -y side (right arm), tops on the +y side (left arm)."""
    return tuple(cfg["cushions"]["bins"][carton][role])


def web_pose(cfg, carton, role, origin=None, yaw=None):
    """World position of the grasp-web centre (top surface) of an insert and the world direction of the jaw closing
    axis. Default: the insert lying in its bin; with origin=(x, y, z_bottom) and yaw: the insert placed there."""
    x, y, yaw0 = bin_pose(cfg, carton, role)
    origin = origin or (x, y, 0.005)
    a = np.radians(yaw0 if yaw is None else yaw)
    w = cfg["cushions"]["web"][carton]
    wx, wy = w[role]
    c, s = np.cos(a), np.sin(a)
    ax = np.array([c, s, 0.0]) if w["close"] == "x" else np.array([-s, c, 0.0])
    return [origin[0] + c * wx - s * wy, origin[1] + s * wx + c * wy, origin[2] + cfg["cushions"]["thickness"]], ax


def add_cushion(spec, cfg, carton, role):
    C = cfg["cushions"]
    x, y, yaw = bin_pose(cfg, carton, role)
    b = spec.worldbody.add_body(name=f"cushion_{role}{carton}", pos=[x, y, 0.005], quat=quat_z(yaw))
    b.add_freejoint()
    for k, (c, h) in enumerate(cushion_boxes(cfg, carton, role)):
        g = b.add_geom(name=f"cushion_{role}{carton}_g{k}", type=BOX, size=h, pos=c, material="epe",
                       friction=[0.6, 0.005, 0.0001], solref=C["solref"], solimp=C["solimp"], solmix=100.0)
        g.density = 30.0
    return b


# ----------------------------------------------------------------------------------------------- cartons
def carton_dims(cfg, name):
    ix, iy, depth = cfg["cartons"][name]["inner"]
    t = cfg["cartons"]["board"]
    return dict(ix=ix, iy=iy, depth=depth, t=t, fd=ix / 2, ztop=depth + t,
                closed_top=depth + 3 * t + 0.0005)       # top face of the closed majors (carton frame)


def holder_positions(cfg, carton, y, retracted=0.0, upright=0.0):
    line = cfg["line"]
    h, d = line["holders"], carton_dims(cfg, carton)
    positions = {}
    for major, key, axis in ((True, "holder_deg", 0), (False, "minor_holder_deg", 1)):
        open_angle = np.radians(cfg["cartons"][key])
        angle = open_angle + (np.radians(h["upright_deg"]) - open_angle) * upright
        r = h["reach"] * d["fd"]
        rim = line["z"] + d["ztop"] + (d["t"] + 0.0005 if major else 0)
        # Position the inner surface of each round guide tangent to the open board.
        hinge = (d["ix"] if major else d["iy"]) / 2 + d["t"]
        outset = hinge - r * np.cos(angle) - h["radius"] * np.sin(angle)
        z = rim + r * np.sin(angle) - h["radius"] * np.cos(angle)
        parked = hinge - r * np.cos(open_angle) - h["radius"] * np.sin(open_angle) + h["retract"]
        parked_z = rim + r * np.sin(open_angle) - h["radius"] * np.cos(open_angle) - h["lower"]
        # Lift above the free edge before sliding out over the flap, then descend to the original parked position.
        lift, slide, lower = smoothstep(np.clip(3 * retracted - np.arange(3), 0.0, 1.0))
        over_tip = rim + d["fd"] + d["t"] + h["radius"] + h["clear_tol"]
        z += lift * (over_tip - z)
        z += lower * (parked_z - z)
        for side in (-1, 1):
            point = np.array([line["x"], y, z])
            point[axis] += side * (outset + (parked - outset) * slide)
            if not major:
                point[0] -= h["minor_side_travel"] * slide
            positions[f"holder_{'major' if major else 'minor'}{side}"] = point
    return positions


def _flap_holders(spec, cfg, robot_only):
    line, h = cfg["line"], cfg["line"]["holders"]
    wb = spec.worldbody
    r = h["radius"]
    positions = holder_positions(cfg, "B", line["feed_y"], retracted=not robot_only)
    if not robot_only:
        carriage = wb.add_body(name="holder_carriage")
        carriage.add_joint(name="holder_travel", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 1, 0],
                           damping=0.02, armature=0.02)
        carriage.add_joint(name="holder_lower", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1],
                           damping=0.1, armature=0.02)
        carriage.add_geom(type=BOX, size=[0.06, 0.03, 0.003], pos=[line["x"], 0, line["z"] - 0.09],
                          material="frame", mass=0.08, contype=0, conaffinity=0)
    for name, pos in positions.items():
        major = "major" in name
        half_length = h["guide_half_length"] if major else h["minor_half_length"]
        kwargs = dict(name=name, type=CAPSULE, size=[r, half_length, 0],
                      quat=[0.70710678, -0.70710678, 0, 0] if major else [0.70710678, 0, 0.70710678, 0],
                      material="steel", priority=2, condim=1, **HARD)
        if robot_only:
            wb.add_geom(pos=pos, **kwargs)
        else:
            side = -1 if name.endswith("-1") else 1
            base = holder_positions(cfg, "B", 0)[name]
            slide = carriage.add_body(name=name, pos=base)
            axis = [side, 0, 0] if major else [0, side, 0]
            slide.add_joint(name=name, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=axis, damping=0.5, armature=0.002)
            if not major:
                slide.add_joint(name=f"{name}_side", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0],
                                damping=0.5, armature=0.002)
            height = f"{name}_height"
            slide.add_joint(name=height, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1],
                            damping=0.5, armature=0.002)
            # A transport latch fixes the guide to the common lift until the upright stroke starts.
            spec.add_equality(name=f"{height}_latch", type=mujoco.mjtEq.mjEQ_JOINT,
                              objtype=mujoco.mjtObj.mjOBJ_JOINT, name1=height,
                              solref=HARD["solref"], solimp=[0.999, 0.999, 0.001, 0.5, 2])
            slide.add_geom(mass=0.015, **kwargs)
    # End uprights anchored to the side of the line frame.
    for side in (-1, 1):
        x = line["x"] + side * ((line["belt_x"][1] - line["belt_x"][0]) / 2 + 0.020)
        y = line["feed_y"] - h["guide_half_length"]
        wb.add_geom(name=f"holder_post{side}", type=BOX, size=[0.005, 0.008, 0.072],
                    pos=[x, y, line["z"] - 0.05], material="frame")
        wb.add_geom(name=f"holder_base{side}", type=BOX, size=[0.014, 0.018, 0.006],
                    pos=[x, y, line["z"] - 0.117], material="frame")


def add_carton(spec, cfg, name, pos):
    """RSC (FEFCO 0201): majors hinged on the +-x walls, minors on the +-y ends. Flap joints carry no spring:
    the board's crease memory is the environment model in sim/world.py."""
    d = carton_dims(cfg, name)
    ix, iy, depth, t, fd = d["ix"], d["iy"], d["depth"], d["t"], d["fd"]
    c = spec.worldbody.add_body(name=f"carton{name}", pos=pos)
    c.add_freejoint()
    kw = dict(material="board", friction=[cfg["cartons"]["mu"], 0.005, 0.0001], condim=3, **HARD)
    c.add_geom(name=f"carton{name}_bottom", type=BOX, size=[ix / 2 + t, iy / 2 + t, t / 2], pos=[0, 0, t / 2],
               mass=0.04, **kw)
    for sx in (-1, 1):
        c.add_geom(name=f"carton{name}_wx{sx}", type=BOX, size=[t / 2, iy / 2 + t, depth / 2],
                   pos=[sx * (ix / 2 + t / 2), 0, depth / 2 + t], mass=0.025, **kw)
    for sy in (-1, 1):
        c.add_geom(name=f"carton{name}_wy{sy}", type=BOX, size=[ix / 2 + t, t / 2, depth / 2],
                   pos=[0, sy * (iy / 2 + t / 2), depth / 2 + t], mass=0.015, **kw)
    jkw = dict(type=HINGE, range=[-0.05, 2.7], damping=0.01, armature=0.002)
    for sx in (-1, 1):                     # angle 0 = closed (horizontal, pointing to the seam), + opens upward
        fl = c.add_body(name=f"carton{name}_major{sx}", pos=[sx * (ix / 2 + t), 0, d["ztop"] + t + 0.0005])
        fl.add_joint(name=f"carton{name}_majorj{sx}", axis=[0, sx, 0], **jkw)
        fl.add_geom(name=f"carton{name}_majorg{sx}", type=BOX, size=[fd / 2, iy / 2 - 0.002, t / 2],
                    pos=[-sx * fd / 2, 0, t / 2], mass=0.012, **kw)
    for sy in (-1, 1):
        fl = c.add_body(name=f"carton{name}_minor{sy}", pos=[0, sy * (iy / 2 + t), d["ztop"]])
        fl.add_joint(name=f"carton{name}_minorj{sy}", axis=[-sy, 0, 0], **jkw)
        fl.add_geom(name=f"carton{name}_minorg{sy}", type=BOX, size=[ix / 2 - 0.002, fd / 2, t / 2],
                    pos=[0, -sy * fd / 2, t / 2], mass=0.006, **kw)
    return c


# ----------------------------------------------------------------------------------------------- static cell
def _static_cell(spec, cfg):
    wb = spec.worldbody
    T, inf, L, A = cfg["table"], cfg["infeed"], cfg["line"], cfg["arms"]
    wb.add_geom(name="floor", type=PLANE, size=[5, 5, 0.1], pos=[0, 0, -0.75], material="floor")
    # bench: a front strip (slide-to-edge datum) and two side panels; the infeed belt fills the middle
    ex, x1, hw = T["edge_x"], T["edge_x"] + T["length"], T["width"] / 2
    bench = dict(type=BOX, material="bench", friction=[0.3, 0.005, 0.0001], priority=1, **HARD)
    wb.add_geom(name="table", size=[(inf["x"][0] - ex) / 2, hw, 0.02], pos=[(ex + inf["x"][0]) / 2, 0, -0.02], **bench)
    for sy in (-1, 1):
        yc = sy * (inf["y_half"] + hw) / 2
        wb.add_geom(name=f"table_{'l' if sy > 0 else 'r'}", size=[(x1 - inf["x"][0]) / 2, (hw - inf["y_half"]) / 2, 0.02],
                    pos=[(inf["x"][0] + x1) / 2, yc, -0.02], **bench)
    for sx in (ex + 0.05, x1 - 0.05):
        for sy in (-hw + 0.05, hw - 0.05):
            wb.add_geom(type=BOX, size=[0.03, 0.03, 0.355], pos=[sx, sy, -0.395], material="frame", contype=0,
                        conaffinity=0)
    # belts: frictionless contact here; the belt traction is the environment's belt model (sim/world.py)
    belt = dict(type=BOX, material="belt", friction=[0, 0, 0], condim=1, priority=3, **HARD)
    wb.add_geom(name="belt_infeed", size=[(inf["x"][1] - inf["x"][0]) / 2, inf["y_half"], 0.02],
                pos=[(inf["x"][0] + inf["x"][1]) / 2, 0, -0.02], **belt)
    bx0, bx1 = L["belt_x"]
    seg = {"feed": (L["y"][0], L["nest_y"] - 0.20), "nest": (L["nest_y"] - 0.20, L["out_y"]),
           "out": (L["out_y"], L["y"][1])}
    for nm, (y0, y1) in seg.items():
        wb.add_geom(name=f"belt_{nm}", size=[(bx1 - bx0) / 2, (y1 - y0) / 2, 0.02],
                    pos=[(bx0 + bx1) / 2, (y0 + y1) / 2, L["z"] - 0.02], **belt)
    for y in np.arange(L["y"][0] + 0.03, L["y"][1], 0.06):          # visible roller ends at the line sides
        for x in (bx0 - 0.012, bx1 + 0.012):
            wb.add_geom(type=CYL, size=[0.012, 0.008], pos=[x, y, L["z"] - 0.012], quat=[0.7071, 0, 0.7071, 0],
                        material="roller", contype=0, conaffinity=0)
    wb.add_geom(name="line_end", type=BOX, size=[(bx1 - bx0) / 2, 0.01, 0.03],     # accumulation stop at the line end
                pos=[(bx0 + bx1) / 2, L["y"][1] - 0.01, L["z"] + 0.03], material="safety", **HARD)
    wb.add_geom(name="line_frame", type=BOX, size=[(bx1 - bx0) / 2 + 0.03, (L["y"][1] - L["y"][0]) / 2, 0.08],
                pos=[(bx0 + bx1) / 2, (L["y"][0] + L["y"][1]) / 2, L["z"] - 0.12], material="frame")
    tx0, tx1 = L["tray_x"]
    wb.add_geom(name="catch_tray", type=BOX, size=[(tx1 - tx0) / 2, 0.45, 0.01], pos=[(tx0 + tx1) / 2, 0, L["z"] - 0.01],
                material="steel", friction=[0.4, 0.005, 0.0001], **HARD)
    # erector output: the unused carton waits here (off the line) until it is requested
    wb.add_geom(name="erector_deck", type=BOX, size=[0.13, 0.3, 0.01], pos=[0.45, -0.88, L["z"] - 0.01],
                material="steel", friction=[0.4, 0.005, 0.0001], **HARD)
    # flap hold-down rails over the outbound rollers, with an inclined lead-in
    r0, r1 = L["rail_y"]
    zr = L["z"] + max(carton_dims(cfg, c)["closed_top"] for c in "AB") + L["rail_top_clearance"] + 0.006
    lead, rise = L["rail_lead"], 0.04
    half_width, thickness = 0.01, 0.012
    # One convex profile leaves no vertical collision face at the ramp-to-flat transition.
    profile = [(-lead, rise), (0, 0), (r1 - r0, 0),
               (r1 - r0, thickness), (-lead, rise + thickness)]
    spec.add_mesh(name="hold_down_rail",
                  uservert=[v for x in (-half_width, half_width) for y, z in profile for v in (x, y, z)])
    rail = dict(type=BOX, material="steel", friction=[0.1, 0.005, 0.0001], priority=1, **HARD)
    for sx in (-1, 1):
        x = L["x"] + sx * 0.035
        wb.add_geom(name=f"rail{sx}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="hold_down_rail",
                    pos=[x, r0, zr - thickness / 2], **{k: v for k, v in rail.items() if k != "type"})
    # case sealer gantry at sealer_y (taping is an environment action)
    ys = L["sealer_y"]
    for x in (L["x"] - 0.18, L["x"] + 0.16):
        wb.add_geom(name=f"sealer_col{x:+.2f}", type=BOX, size=[0.025, 0.04, 0.24], pos=[x, ys, L["z"] + 0.08],
                    material="frame")
    wb.add_geom(name="sealer_beam", type=BOX, size=[0.19, 0.05, 0.03], pos=[L["x"] - 0.01, ys, L["z"] + 0.32],
                material="frame")
    wb.add_geom(name="sealer_head", type=BOX, size=[0.03, 0.06, 0.05], pos=[L["x"], ys, zr + 0.06],
                material="safety", contype=0, conaffinity=0)
    # cushion bins (shallow trays)
    for nm in "AB":
        for role in ("bottom", "top"):
            x, y, yaw = bin_pose(cfg, nm, role)
            ix, iy, _ = cfg["cartons"][nm]["inner"]
            wb.add_geom(name=f"bin_{role}{nm}", type=BOX, size=[ix / 2 + 0.01, iy / 2 + 0.01, 0.0025],
                        pos=[x, y, 0.0025], quat=quat_z(yaw), material="steel", **HARD)
    # robot pedestals
    bz = A["base_z"]
    for side, sy in (("left", 1), ("right", -1)):
        wb.add_geom(name=f"ped_{side}", type=BOX, size=[0.15, 0.15, (0.75 + bz) / 2],
                    pos=[A["base_x"], sy * A["base_y"], bz - (0.75 + bz) / 2], material="frame")


def _station(spec, cfg):
    """Packing-station mechanisms (mocap, moved by the environment): width-adjustable side guides along the line and the
    pop-up stop gates. Initial placement fits carton B."""
    L, G = cfg["line"], cfg["line"]["guide"]
    d = carton_dims(cfg, "B")
    z = L["z"] + G["height"] / 2
    ylen = (L["y"][1] - L["y"][0]) / 2
    for sx in (-1, 1):
        b = spec.worldbody.add_body(name=f"guide{sx}", mocap=True,
                                    pos=[L["x"] + sx * (d["ix"] / 2 + d["t"] + G["lateral_gap"] + G["t"] / 2),
                                         (L["y"][0] + L["y"][1]) / 2, z])
        b.add_geom(name=f"guide{sx}_g", type=BOX, size=[G["t"] / 2, ylen, G["height"] / 2], material="steel",
                   friction=[0.3, 0.005, 0.0001], priority=1, **HARD)
    gate = spec.worldbody.add_body(name="gate", mocap=True,
                                   pos=[L["x"], L["nest_y"] + d["iy"] / 2 + d["t"] + G["gap"] + G["t"] / 2, z])
    gate.add_geom(name="gate_g", type=BOX, size=[(L["belt_x"][1] - L["belt_x"][0]) / 2, G["t"] / 2, G["height"] / 2],
                  material="safety", priority=1, **HARD)
    pre = spec.worldbody.add_body(name="pre_gate", mocap=True,
                                  pos=[L["x"], L["pre_y"] + d["iy"] / 2 + d["t"] + G["gap"] + G["t"] / 2, z])
    pre.add_geom(name="pre_gate_g", type=BOX, size=[(L["belt_x"][1] - L["belt_x"][0]) / 2, G["t"] / 2, G["height"] / 2],
                 material="safety", priority=1, **HARD)


def _keepouts(spec, cfg):
    """Planner keep-out volumes of a carton standing at the packing station, per carton type: its four walls and floor
    (inflated by a margin; the inside is free for the tool) and its open flaps. control/ik.py enables the set that
    matches the active carton and its state."""
    L = cfg["line"]
    for nm in "AB":
        d = carton_dims(cfg, nm)
        z0, m, t = L["z"], 0.004, d["t"]
        rim = z0 + d["ztop"]
        hx, hy = d["ix"] / 2 + t, d["iy"] / 2 + t                 # outer half sizes
        zc, hz = (rim + z0) / 2, (rim - z0) / 2 + m
        kw = dict(type=BOX, rgba=[1, 0, 0, 0.1], group=5)
        for sx in (-1, 1):
            spec.worldbody.add_geom(name=f"keepout{nm}_wx{sx}", size=[t / 2 + m, hy + m, hz],
                                    pos=[L["x"] + sx * (hx - t / 2), L["nest_y"], zc], **kw)
        for sy in (-1, 1):
            spec.worldbody.add_geom(name=f"keepout{nm}_wy{sy}", size=[hx + m, t / 2 + m, hz],
                                    pos=[L["x"], L["nest_y"] + sy * (hy - t / 2), zc], **kw)
        a = np.radians(cfg["cartons"]["holder_deg"])
        for sx in (-1, 1):                 # majors held open by the holders: a thin plate along the flap's real direction
            dx, dz = -sx * np.cos(a), np.sin(a)                      # a=0 points at the seam, 180 deg outward
            hinge = np.array([L["x"] + sx * (d["ix"] / 2 + t), L["nest_y"], z0 + d["ztop"] + t])
            c = hinge + d["fd"] / 2 * np.array([dx, 0.0, dz])
            beta = np.arctan2(-dz, dx)
            spec.worldbody.add_geom(name=f"keepout{nm}_maj{sx}", size=[d["fd"] / 2 + m, hy + m, t / 2 + m], pos=c,
                                    quat=[np.cos(beta / 2), 0, np.sin(beta / 2), 0], **kw)
        for sx in (-1, 1):                 # majors standing vertical (flaps released by the holders, not yet folded)
            spec.worldbody.add_geom(name=f"keepout{nm}_maj90{sx}", size=[t / 2 + m, hy + m, d["fd"] / 2 + m],
                                    pos=[L["x"] + sx * (d["ix"] / 2 + t), L["nest_y"], z0 + d["ztop"] + t + d["fd"] / 2], **kw)
        for sy in (-1, 1):                 # minors standing vertical
            spec.worldbody.add_geom(name=f"keepout{nm}_min90{sy}", size=[hx + m, t / 2 + m, d["fd"] / 2 + m],
                                    pos=[L["x"], L["nest_y"] + sy * (d["iy"] / 2 + t), z0 + d["ztop"] + d["fd"] / 2], **kw)
        am = np.radians(cfg["cartons"]["minor_holder_deg"])
        for sy in (-1, 1):                 # minors held open by the ploughs
            dy, dz = -sy * np.cos(am), np.sin(am)
            hinge = np.array([L["x"], L["nest_y"] + sy * (d["iy"] / 2 + t), z0 + d["ztop"]])
            c = hinge + d["fd"] / 2 * np.array([0.0, dy, dz])
            gam = np.arctan2(dz, dy)
            spec.worldbody.add_geom(name=f"keepout{nm}_min{sy}", size=[hx + m, d["fd"] / 2 + m, t / 2 + m], pos=c,
                                    quat=[np.cos(gam / 2), np.sin(gam / 2), 0, 0], **kw)


# ----------------------------------------------------------------------------------------------- build
def build(cfg=None, robot_only=False, product=None):
    """product = dict(kind, pos, yaw_deg, mass, com) or None (empty cell)."""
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
    _materials(spec)
    wb = spec.worldbody
    wb.add_light(pos=[0.4, 0.2, 2.5], dir=[0, -0.1, -1], diffuse=[0.45, 0.45, 0.45], specular=[0.05] * 3,
                 castshadow=True)
    wb.add_light(pos=[-1.0, 1.0, 2.0], dir=[0.5, -0.5, -1], diffuse=[0.25] * 3, specular=[0.0] * 3, castshadow=False)

    _static_cell(spec, cfg)
    _flap_holders(spec, cfg, robot_only)
    A = cfg["arms"]
    for side, sy in (("left", 1), ("right", -1)):
        fr = wb.add_frame(pos=[A["base_x"], sy * A["base_y"], A["base_z"]], quat=[0, 0, 0, 1])
        spec.attach(_arm(), prefix=f"{side}/", frame=fr)
    C = cfg["camera"]
    wb.add_camera(name="overhead", pos=C["pos"], quat=[1, 0, 0, 0], fovy=C["fovy"])
    for nm, pos, tgt in (("view", [-0.85, -1.25, 0.95], [0.2, 0.0, -0.05]),
                         ("line", [0.95, -0.9, 0.55], [0.14, 0.05, -0.1])):
        wb.add_camera(name=nm, pos=pos, xyaxes=_lookat(pos, tgt), fovy=50)

    if robot_only:
        _keepouts(spec, cfg)
        G, d = cfg["line"]["guide"], carton_dims(cfg, "B")
        for sx in (-1, 1):                 # side guides at their widest setting
            wb.add_geom(name=f"guide{sx}_g", type=BOX, size=[G["t"] / 2, 0.85, G["height"] / 2],
                        pos=[cfg["line"]["x"] + sx * (d["ix"] / 2 + d["t"] + G["lateral_gap"] + G["t"] / 2), 0.05,
                             cfg["line"]["z"] + G["height"] / 2])
        return spec

    _station(spec, cfg)
    if product is not None:
        add_product(spec, cfg, product["kind"], product["pos"], product["yaw_deg"], product["mass"], product["com"])
    L = cfg["line"]
    for nm in "AB":
        px, py = cfg["cartons"][nm]["parked"]
        add_carton(spec, cfg, nm, [px, py, L["z"]])
        for role in ("bottom", "top"):
            add_cushion(spec, cfg, nm, role)
    return spec


if __name__ == "__main__":
    cfg = load_cfg()
    for kind in ("PLATE", "VASE"):
        m = build(cfg, product=dict(kind=kind, pos=[0.6, 0, product_rest_z(cfg, kind)], yaw_deg=0, mass=0.7,
                                    com=[0.01, 0.0])).compile()
        print(kind, "nq", m.nq, "nv", m.nv, "nbody", m.nbody, "ngeom", m.ngeom, "nu", m.nu)
    m = build(cfg, robot_only=True).compile()
    print("robot_only nbody", m.nbody, "ngeom", m.ngeom)
