"""Translational admittance on gravity-compensated F/T:  D xdot + K x = F_ext - F_ref (per axis)."""
import numpy as np


class Admittance:
    def __init__(self, D=400.0, K=800.0, xmax=0.03, axes=(0, 0, 1)):
        self.D, self.K, self.xmax = D, K, xmax
        self.axes = np.asarray(axes, float)
        self.x = 0.0

    def reset(self):
        self.x = 0.0

    def step(self, f_meas_along, f_ref, dt):
        """f_meas_along: measured contact force along the compliant axis (N, positive = pushing back).
        Returns the offset (m) to add along the axis (positive = move further into contact)."""
        err = f_ref - f_meas_along            # need more push -> move into contact
        xdot = (err - self.K * self.x) / self.D
        self.x = float(np.clip(self.x + xdot * dt, -self.xmax, self.xmax))
        return self.x
