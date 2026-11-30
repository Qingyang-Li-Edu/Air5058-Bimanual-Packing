import pathlib
import sys
import warnings

import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from sim.scene_builder import build, load_cfg, product_rest_z  # noqa: E402
from sim.world import World  # noqa: E402


@pytest.mark.parametrize("kind", ["PLATE", "VASE"])
def test_world_compiles(kind):
    cfg = load_cfg()
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        m = build(cfg, product=dict(kind=kind, pos=[0.6, 0, product_rest_z(cfg, kind)], yaw_deg=0, mass=0.7,
                                    com=[0.01, 0.0])).compile()
    assert m.nu == 14                        # 2 x (6 arm joints + 1 gripper)
    d = mujoco.MjData(m)
    mujoco.mj_step(m, d)
    assert d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number == 0


def test_robot_only_compiles():
    m = build(load_cfg(), robot_only=True).compile()
    assert m.nu == 14 and m.nbody > 20
    assert "item" not in [m.body(i).name for i in range(m.nbody)]


@pytest.mark.parametrize("seed", [1, 2])
def test_item_rests_on_stopped_infeed(seed):
    w = World(seed=seed, f1=False, f2=False, render=False)
    for _ in range(150):                     # 3 s: the belt brings the item to the photo-eye and stops
        pkt = w.step()
    assert pkt.station["infeed_stopped"]
    p = w.data.body("item").xpos
    assert 0.38 < p[0] < 0.52 and abs(p[1]) < 0.06
    assert np.isfinite(w.item_force_peak) and w.item_force_peak < 15.0


def _run(w, cmd, until, t_max):
    while w.data.time < t_max:
        w.step(cmd)
        if until():
            return True
    return False


@pytest.mark.parametrize("seed", [1, 2])
def test_carton_flow_and_sealing(seed):
    """feed -> pre-station stop -> advance -> station gate -> (hands fold) -> rollers -> rails -> sealer."""
    w = World(seed=seed, f1=False, f2=False, render=False)
    c = "A" if w.kind == "PLATE" else "B"
    cmd = dict(q=w.cmd["q"], grip=w.cmd["grip"], station={"feed_carton": c})
    cfg = w.cfg
    assert _run(w, cmd, lambda: w.status()["carton_at_prestation"], 15)
    assert abs(w.data.body(f"carton{c}").xpos[1] - cfg["line"]["pre_y"]) < 0.02
    assert w.holders and np.degrees(w.data.qpos[w.flaps[f"carton{c}_majorj1"]["qadr"]]) > 95   # held open
    cmd["station"]["carton_advance"] = "go"
    assert _run(w, cmd, lambda: w.status()["carton_at_station"], 30)
    assert abs(w.data.body(f"carton{c}").xpos[1] - cfg["line"]["nest_y"]) < 0.02
    cmd["station"].update(holders="retracted", gate="down", nest_roller="on")
    flaps = [f for f in w.flaps.values() if f["carton"] == c]
    for _ in range(int(14 / 0.02)):          # stand-in for the hands: hold all flaps shut until the rails take over
        if w.data.body(f"carton{c}").xpos[1] < cfg["line"]["rail_y"][0]:
            for f in flaps:
                w.data.qpos[f["qadr"]], w.data.qvel[f["dof"]] = 0.0, 0.0
        w.step(cmd)
        if w.taped:
            break
    assert w.taped and w.status()["sealed"]


def test_f1_collision_pushes_the_forearm():
    def run(f1):
        w = World(seed=4, f1=f1, f2=False, render=False)
        w.faults.f1_by_hold, w.faults.f1_at, w.faults.f1_dur = False, 0.2, 0.3
        w.faults.f1_force = np.array([70.0, 0.0, 0.0])
        w.faults.f1_side = "left"
        err = 0.0
        for _ in range(60):
            pkt = w.step()
            err = max(err, float(np.abs(pkt.q["left"] - w.cmd["q"]["left"]).max()))
        return w, err
    w, hit = run(True)
    _, free = run(False)
    names = [e[1] for e in w.faults.events]
    assert "F1_collision" in names and "F1_end" in names
    assert hit > 5 * max(free, 1e-4)         # the bump is visible in the joint tracking error


def test_f2_gige_faults():
    from sim.uncertainty import FaultModel, apply_fault_image
    cfg = load_cfg()
    fm = FaultModel(np.random.default_rng(0), True, True, cfg["faults"]["f1"], cfg["faults"]["f2"])
    fm.armed_cam = True
    modes = [fm.step_cam(0.1 * k, 640 * 480) for k in range(2000)]
    kinds = [m[0] for m in modes if m]
    assert {"drop", "loss"} <= set(kinds) and 0.15 < len(kinds) / 2000 < 0.5      # bursty BAD state, ~21 % stationary
    img = np.full((480, 640, 3), 200, np.uint8)
    out = apply_fault_image(img, "loss", dict(starts=[1000, 100000], packet_px=2800))
    assert (out == 0).all(axis=2).sum() == 2 * 2800 and (img == 200).all()          # input untouched, black runs only
    fm.blackouts = [(1.0, 2.0)]
    assert fm.step_cam(1.5, 1) == ("drop", {}) and fm._blackout_on
