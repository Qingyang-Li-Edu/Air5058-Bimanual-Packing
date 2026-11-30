"""Min-jerk / SLERP Cartesian trajectories (shared time parameterisation for bimanual steps)."""
import mink
import numpy as np


def minjerk(s):
    s = np.clip(s, 0.0, 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5


class Segment:
    """Interpolates SE3 from T0 to T1 over duration T."""

    def __init__(self, T0, T1, duration):
        self.T0, self.T1, self.T = T0, T1, max(duration, 1e-3)
        self.delta = (T0.inverse() @ T1).log()

    def at(self, t):
        s = minjerk(t / self.T)
        return self.T0 @ mink.SE3.exp(self.delta * s)

    def done(self, t):
        return t >= self.T


def duration_for(T0, T1, vmax=0.25, wmax=0.8, tmin=0.4):
    d = (T0.inverse() @ T1)
    lin = np.linalg.norm(d.translation())
    ang = np.linalg.norm(d.rotation().log())
    return max(tmin, 1.875 * lin / vmax, 1.875 * ang / wmax)   # 1.875 = peak/mean speed of min-jerk
