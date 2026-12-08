"""Reference path utilities: resampling, arc length, tangent, and a progress-aware projection."""
import numpy as np


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


class Path:
    """A polyline resampled every `ds` metres. Angles are ENU (0 = +x, counter-clockwise positive)."""

    def __init__(self, pts, ds=0.25):
        pts = np.asarray(pts, float)
        out = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            n = max(1, int(np.ceil(np.hypot(*(b - a)) / ds)))
            out += [a + (b - a) * k / n for k in range(1, n + 1)]
        self.P = np.array(out)
        d = np.diff(self.P, axis=0)
        seg = np.hypot(d[:, 0], d[:, 1])
        keep = np.r_[True, seg > 1e-9]
        self.P = self.P[keep]
        d = np.diff(self.P, axis=0)
        self.S = np.r_[0.0, np.cumsum(np.hypot(d[:, 0], d[:, 1]))]
        T = np.arctan2(d[:, 1], d[:, 0])
        self.T = np.r_[T, T[-1]]
        self.length = float(self.S[-1])

    def project(self, x, y, i_prev=0, window_m=6.0):
        """Nearest point within `window_m` ahead/behind the previous index (avoids jumps where the path crosses
        itself). Returns (index, signed cross-track error [m, + = left of path], tangent [rad])."""
        n = int(window_m / max(self.S[1] - self.S[0], 1e-3)) + 1
        lo, hi = max(0, i_prev - n // 3), min(len(self.P), i_prev + n)
        d2 = (self.P[lo:hi, 0] - x) ** 2 + (self.P[lo:hi, 1] - y) ** 2
        i = lo + int(np.argmin(d2))
        t = self.T[i]
        xte = -np.sin(t) * (x - self.P[i, 0]) + np.cos(t) * (y - self.P[i, 1])
        return i, float(xte), float(t)
