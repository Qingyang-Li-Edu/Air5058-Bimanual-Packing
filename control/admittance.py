"""The one admittance law of the cell (PLAN_v1.md section 6), used by every force-controlled skill: touch-down,
cushion press, flap sweeps and the press-and-follow of Step 6.

    D xdot + K x = f_ref - f_meas        (along one axis, force = push of the environment on the tool)

The measured force goes through a first-order low-pass first. K = 0 is a pure damper (the tool creeps until the contact
force equals the reference: pressing, sweeping, following); K > 0 is a compliant spring around the nominal position.
`step` returns the offset along the axis (positive = further into the contact).
"""
import numpy as np


class Admittance:
    def __init__(self, D=1500.0, K=0.0, xmax=0.03, tau=0.05, enabled=True):
        self.D, self.K, self.xmax, self.tau = D, K, xmax, tau
        self.x = 0.0
        self.f = None
        self.enabled = enabled

    def reset(self, x=0.0):
        self.x, self.f = x, None

    def step(self, f_meas, f_ref, dt):
        if not self.enabled:
            return 0.0
        self.f = f_meas if self.f is None else self.f + (f_meas - self.f) * min(1.0, dt / self.tau)
        xdot = (f_ref - self.f - self.K * self.x) / self.D
        self.x = float(np.clip(self.x + xdot * dt, -self.xmax, self.xmax))
        return self.x
