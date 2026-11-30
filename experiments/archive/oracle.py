"""Calibration-only oracle estimator (reads ground truth). NOT used by the final controller."""
import numpy as np
from types import SimpleNamespace


class OracleEst:
    def __init__(self, world):
        self.w = world
        cfg = world.cfg
        self.half = np.array(cfg["items"][world.ep["size"]]["half"])
        self.item = SimpleNamespace(pos=None, yaw=0.0, half=self.half, size=world.ep["size"])
        self.update(None, None)

    def update(self, pkt, ac):
        d = self.w.data
        p = d.body("item").xpos.copy(); R = d.body("item").xmat.reshape(3, 3)
        self.item.pos = p
        self.item.yaw = float(np.arctan2(R[1, 0], R[0, 0]))
        self.item.R = R.copy()

    def gripper_gap(self, g):
        return 2 * (0.0467 - 0.053 * g) - 0.008
