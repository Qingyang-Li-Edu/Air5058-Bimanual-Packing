from types import SimpleNamespace
from unittest.mock import Mock

import mink
import numpy as np

from fsm import skills
from fsm.task_fsm import _set_down_vase, supervision
from sim.scene_builder import load_cfg


def test_braced_vase_stop_returns_above_flaps_before_moving_to_table(monkeypatch):
    cfg = load_cfg()
    rim, tips, _ = skills.vase_carton_heights(cfg)
    foot = np.array([cfg["line"]["x"], cfg["line"]["nest_y"], rim])
    left = skills.pose(foot + [0, 0, skills.NECK_Z], skills.DOWN, skills.X)
    rel = left.inverse() @ skills.pose(foot + [0, -0.065, skills.BRACE_Z], skills.Y, skills.X)
    measured_right = mink.SE3.from_translation(np.array([0, 0.005, 0])) @ left @ rel
    actual = {"left": left, "right": measured_right}
    station = {"carton_at_station": True, "protective_stop": "right", "protective_reset_ready": True}
    ac = SimpleNamespace(station={}, sync=Mock(), tcp=actual.__getitem__,
                         set_carton=Mock(), env_force=lambda _: np.array([0, 0, 2.0]))
    ctx = SimpleNamespace(cfg=cfg, kind="VASE", t=1.0, state="STEP3", ac=ac, log=Mock(),
                          hold_armed=True, brace_armed=True, pkt=SimpleNamespace(station=station),
                          held={"rel_right": rel}, vase_pick=skills.pose([0.44, 0, skills.NECK_Z], skills.DOWN, skills.X))
    monitor = supervision()
    assert monitor(ctx) == ("pause", "PROTECTIVE_STOP")
    assert ac.station["protective_reset"]
    station["protective_stop"] = None
    assert isinstance(monitor(ctx), skills.GripLost)
    assert ac.sync.call_count == 2

    moves = []

    def move(_ctx, targets, **_kwargs):
        moves.append(targets)
        actual.update(targets)
        yield

    def land(_ctx, targets, **kwargs):
        assert set(targets) == {"left", "right"}
        assert kwargs["load_sides"] == ("left",)
        yield

    monkeypatch.setattr("fsm.task_fsm.movel", move)
    monkeypatch.setattr(skills, "touch_down", land)
    list(_set_down_vase(ctx, braced=True, foot=foot))

    up, across = moves
    for side, start in (("left", left), ("right", measured_right)):
        np.testing.assert_allclose(up[side].translation()[:2], start.translation()[:2])
        assert up[side].translation()[2] - start.translation()[2] >= tips + skills.OVER_CARTON - rim - 1e-9
        np.testing.assert_allclose(across[side].translation()[2], up[side].translation()[2], atol=1e-8)
    np.testing.assert_allclose((across["left"].inverse() @ across["right"]).parameters(),
                               rel.parameters(), atol=1e-8)
    ac.set_carton.assert_called_once_with("B", "open", y=cfg["line"]["nest_y"])
