from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from control.motion import MotionFailed
from fsm import skills
from fsm.task_fsm import _hold_problem
from sim.scene_builder import load_cfg


def test_plate_spawn_envelope_fits_infeed():
    cfg = load_cfg()
    hx, hy = (v / 2 for v in cfg["items"]["PLATE"]["size"][:2])
    line = cfg["infeed"]
    yaw = np.linspace(0, np.radians(line["yaw_deg"]), 100)
    assert line["spawn_y"] + np.max(hx * np.sin(yaw) + hy * np.cos(yaw)) < line["y_half"]


@pytest.mark.parametrize("recontact", [True, False])
def test_vase_carry_stops_progress_until_the_brace_recovers(recontact):
    left = skills.pose([0.40, 0, 0.23], skills.DOWN, skills.X)
    right = skills.pose([0.40, -0.06, 0.18], skills.Y, skills.X)
    tracked = []
    ctx = SimpleNamespace(dt=0.02, t=0.0, admittance=True, log=Mock(),
                          held={"rel_right": left.inverse() @ right},
                          pkt=SimpleNamespace(station={"carton_at_station": True}))
    ctx.ac = SimpleNamespace(tcp={"left": left, "right": right}.__getitem__, track=tracked.append,
                             env_force=lambda _: np.array([0, -0.8 if recontact and ctx.t >= 0.9 else 0, 0]))
    goal = skills.pose([0.35, 0, 0.23], skills.DOWN, skills.X)

    def drive():
        for _ in skills._carry_vase(ctx, goal, goal):
            ctx.t += ctx.dt

    if recontact:
        drive()
        np.testing.assert_allclose(tracked[-1]["left"].translation(), goal.translation(), atol=1e-12)
        assert any(c.args[0] == "vase brace contact restored" for c in ctx.log.call_args_list)
    else:
        with pytest.raises(skills.GripLost, match="re-establish"):
            drive()
    np.testing.assert_allclose(tracked[32]["left"].translation(), tracked[40]["left"].translation())
    offsets = [(q["right"].translation() - q["left"].translation())[1] for q in tracked]
    assert max(np.diff(offsets[32:41])) <= skills.BRACE_RECONTACT_SPEED * ctx.dt + 1e-10


def test_vase_relative_tracking_error_is_visible_during_unload():
    left = skills.pose([0.40, 0, 0.23], skills.DOWN, skills.X)
    goal = skills.pose([0.40, -0.06, 0.18], skills.Y, skills.X)
    right = skills.pose([0.40, -0.08, 0.18], skills.Y, skills.X)
    ctx = SimpleNamespace(kind="VASE", cfg=load_cfg(), t=0.0, dt=0.02, hold_armed=True, brace_armed=True,
                          held={"rel_right": left.inverse() @ goal})
    ctx.ac = SimpleNamespace(gap=lambda _: 0.044, env_force=lambda _: np.zeros(3),
                             tcp={"left": left, "right": right}.__getitem__, last_target_t={})
    assert "relative TCP error" in _hold_problem(ctx)


@pytest.mark.parametrize("obstructed", [True, False])
def test_vase_top_descent_retracts_on_contact(monkeypatch, obstructed):
    target = skills.pose([0.14, 0.06, 0.026], skills.DOWN, skills.X)
    poses, moves = [], []

    def move(_ctx, targets, **_kwargs):
        moves.append(targets["left"])
        yield

    def track(targets, *, max_down_lead):
        assert max_down_lead == skills.VASE_TOP_DOWN_LEAD
        poses.append(targets["left"])

    def force(_):
        return np.array([0, 0, 3.0 if obstructed and len(poses) > 3 else 0.0])

    ctx = SimpleNamespace(dt=0.02, ac=SimpleNamespace(env_force=force, track=track, sync=Mock(),
                          tcp=lambda _: poses[-1]))
    monkeypatch.setattr(skills, "movel", move)
    if obstructed:
        with pytest.raises(MotionFailed, match="obstruction"):
            list(skills._lower_vase_top(ctx, "left", target))
        ctx.ac.sync.assert_called_once_with("left")
        np.testing.assert_allclose(moves[-1].translation(), moves[0].translation())
    else:
        list(skills._lower_vase_top(ctx, "left", target))
        np.testing.assert_allclose(poses[-1].translation(), target.translation())


def test_plate_top_retry_limits_opening_before_vertical_retreat(monkeypatch):
    cfg = load_cfg()
    operations = []
    target = skills.web_grasp(cfg, "A", "top")
    ac = SimpleNamespace(tcp=lambda _: target, gap=Mock(side_effect=(0.035, 0.040)), sync=Mock(), payload={},
                         grip_open=lambda _, gap: operations.append(("open", gap)), grip_to=Mock())
    ctx = SimpleNamespace(cfg=cfg, ac=ac, dt=0.02, held={})

    def move(_ctx, targets, **_kwargs):
        operations.append(("move", targets["left"].translation()))
        yield

    monkeypatch.setattr(skills, "move_to", move)
    monkeypatch.setattr(skills, "movel", move)
    list(skills.pick_cushion(ctx, "A", "top"))
    assert operations[3] == ("open", skills.PLATE_TOP_PREGRASP_GAP)
    np.testing.assert_allclose(operations[4][1][:2], target.translation()[:2])
    assert operations[4][1][2] > target.translation()[2]
