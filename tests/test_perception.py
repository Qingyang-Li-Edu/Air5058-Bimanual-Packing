"""Perception on the stopped infeed: product kind and pose from the overhead image alone, with and without F2 faults.
Ground truth is read here only to score the estimate."""
import pathlib
import sys

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from perception.estimator import ProductEstimator, zero_runs  # noqa: E402
from sim.uncertainty import apply_fault_image  # noqa: E402
from sim.world import World  # noqa: E402


def stopped_world(seed, f2=False):
    w = World(seed=seed, f1=False, f2=f2)
    bg = w.commissioning_frame()
    for _ in range(150):
        w.step()
    return w, bg


def error_mm(w, est):
    p = w.data.body("item").xpos
    return float(np.hypot(est.pose[0] - p[0], est.pose[1] - p[1]) * 1e3)


def run(w, est, n_frames):
    errs = []
    while len(errs) < n_frames:
        pkt = w.step()
        est.update(pkt)
        if pkt.overhead is not None and est.initialised:
            errs.append(error_mm(w, est))
    return errs


@pytest.mark.parametrize("seed", range(6))
def test_kind_and_pose_clean(seed):
    w, bg = stopped_world(seed)
    est = ProductEstimator(w.cfg, bg)
    errs = run(w, est, 12)
    assert est.kind == w.kind
    assert max(errs[3:]) < 4.0                                  # mm
    if w.kind == "PLATE":
        yaw_true = np.arctan2(-w.data.body("item").xmat[1], w.data.body("item").xmat[4])
        assert abs(est.pose[2] - yaw_true) < np.radians(3)


def test_zero_run_detector():
    img = np.full((48, 64, 3), 80, np.uint8)
    out = apply_fault_image(img, "loss", dict(starts=[500], packet_px=300))
    m = zero_runs(out, 200)
    assert m.sum() == 300 and not zero_runs(img, 200).any()


@pytest.mark.parametrize("seed", [2, 3])
def test_damaged_frames_do_not_pull_the_estimate(seed):
    w, bg = stopped_world(seed)
    f2 = w.cfg["faults"]["f2"]
    robust, raw = ProductEstimator(w.cfg, bg), ProductEstimator(w.cfg, bg, robust=False)
    rng = np.random.default_rng(seed)
    for _ in range(8):                                          # clean frames first: tracks initialised
        pkt = w.step()
        robust.update(pkt)
        raw.update(pkt)
    worst = {"robust": 0.0, "raw": 0.0}
    n = 0
    while n < 60:
        pkt = w.step()
        if pkt.overhead is not None:
            n += 1
            count = rng.integers(*f2["n_lost"], endpoint=True)
            starts = rng.integers(0, pkt.overhead.shape[0] * pkt.overhead.shape[1], count).tolist()
            pkt.overhead = apply_fault_image(pkt.overhead, "loss", dict(starts=starts, packet_px=f2["packet_px"]))
        robust.update(pkt)
        raw.update(pkt)
        if pkt.overhead is not None:
            worst["robust"] = max(worst["robust"], error_mm(w, robust))
            worst["raw"] = max(worst["raw"], error_mm(w, raw))
    assert worst["robust"] < 8.0
    assert worst["raw"] > 15.0                                  # without the filter a damaged frame is believed
