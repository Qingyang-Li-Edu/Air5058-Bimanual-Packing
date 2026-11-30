"""Camera models built from the calibrated config (intrinsics from fovy, extrinsics from the mount)."""
import numpy as np


class CamModel:
    def __init__(self, pos, x_mj, y_mj, fovy_deg, w=640, h=480):
        """x_mj / y_mj: MuJoCo camera x (right) and y (up) axes in world. OpenCV frame: x right, y down, z forward."""
        x_mj, y_mj = np.asarray(x_mj, float), np.asarray(y_mj, float)
        z_mj = np.cross(x_mj, y_mj)
        self.R_wc = np.column_stack([x_mj, -y_mj, -z_mj])        # columns = cv axes in world
        self.t_wc = np.asarray(pos, float)
        f = (h / 2) / np.tan(np.radians(fovy_deg) / 2)
        self.K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        self.w, self.h = w, h

    def to_world(self, R_cm, t_cm):
        return self.R_wc @ R_cm, self.R_wc @ t_cm + self.t_wc

    def project(self, pts_w):
        pc = (np.asarray(pts_w) - self.t_wc) @ self.R_wc
        uv = (self.K @ pc.T).T
        return uv[:, :2] / uv[:, 2:3]


def overhead_cam(cfg):
    c = cfg["camera"]
    return CamModel(c["pos"], [1, 0, 0], [0, 1, 0], c["fovy"], c["width"], c["height"])


def scanner_cam(cfg):
    s = cfg["scanner"]
    return CamModel(s["pos"], [0, -1, 0], [0, 0, 1], s.get("fovy", 40), cfg["camera"]["width"], cfg["camera"]["height"])
