"""Path-following model-predictive controller for a single-azimuth-thruster boat.

Every 0.1 s the controller chooses thrust duty D and azimuth command delta_c over a 10 s horizon. The inputs are
held piecewise constant over 5 blocks of (1, 1, 2, 3, 3) s, which gives 10 decision variables. The identified model
(loaded at runtime, see model.py; not published) is rolled out in 0.1 s steps, and the cost is sampled every 0.5 s:

    J = sum_k  w_psi (e_psi / 20 deg)^2 + w_xte xte^2 + w_v ((v_along - v_ref) / 0.15)^2      (last sample x2)
        + w_du sum_blocks ( (dD / 10 %)^2 + (d delta / 40 deg)^2 )

e_psi is measured against a pure-pursuit heading to the path point `ref_look_m` ahead of the closest point.
Bounds: d_min <= D <= d_max (d_min = 0 in the last 3 m), |delta_c| <= delta_max.

Solver: SciPy L-BFGS-B on scaled inputs (D/10, delta/30). The gradient is a forward finite difference, and one
vectorised rollout evaluates all 11 perturbations. The solve starts from the best of the shifted previous solution and
10 constant-input guesses, because the heading cost is multi-modal. Iterations are capped (14): a
90 ms budget keeps a 10 Hz loop.

The real azimuth angle is not measured. The controller propagates its own estimate of it from the commands it sent,
and a slow yaw-rate disturbance observer (b_hat, tau 10 s, |b_hat| <= 3 deg/s) absorbs a constant yaw bias. Neither
can remove a zero offset of the azimuth: that error grows with thrust and with the steering angle (see README).
"""
import time

import numpy as np
from scipy.optimize import minimize

from .model import AdvisorModel
from .path import wrap

DEFAULTS = dict(horizon_s=10.0, w_psi=1.0, w_xte=0.5, w_v=0.15, w_du=0.05, d_min=8.0, d_max=25.0, delta_max=54.0,
                ref_look_m=2.0, obs_tau_s=10.0, b_max=3.0, maxiter=14, cruise_speed=0.3)
BLOCKS_S = (1.0, 1.0, 2.0, 3.0, 3.0)
DT = 0.1
SAMPLE = 5


class PathMPC:
    def __init__(self, path, model=None, **cfg):
        self.c = dict(DEFAULTS, **{k: v for k, v in cfg.items() if k in DEFAULTS})
        self.path = path
        self.model = model or AdvisorModel()
        self.nb = len(BLOCKS_S)
        self.blk = np.repeat(np.arange(self.nb), [int(round(b / DT)) for b in BLOCKS_S])
        self.z = None
        self.last = (0.0, 0.0)          # last (D, delta_c) sent
        self.dl_hat = self.Dl_hat = 0.0  # hidden actuator states, propagated from the sent commands
        self.b_hat = 0.0
        self.i_path = 0
        self.solve_ms = 0.0

    # -- estimator side ----------------------------------------------------------------------------------------------
    def observe(self, u, r_meas, dt=DT):
        p = self.model.p
        D, dc = self.last
        self.Dl_hat += min(1.0, dt / p["Td"]) * (D - self.Dl_hat)
        self.dl_hat += min(1.0, dt / p["Tdelta"]) * (dc - self.dl_hat)
        e = r_meas - float(self.model.r_ss(u, self.dl_hat, self.Dl_hat))
        self.b_hat += min(1.0, dt / self.c["obs_tau_s"]) * (e - self.b_hat)
        self.b_hat = float(np.clip(self.b_hat, -self.c["b_max"], self.c["b_max"]))

    # -- optimiser ---------------------------------------------------------------------------------------------------
    def _cost(self, Z, st, win, v_ref, d_lo, d_hi):
        c, nb = self.c, self.nb
        B = Z.shape[0]
        Dm = np.clip(Z[:, :nb] * 10.0, d_lo, d_hi)
        dm = np.clip(Z[:, nb:] * 30.0, -c["delta_max"], c["delta_max"])
        s = {k: np.full(B, float(v)) for k, v in st.items()}
        P, T = self.path.P[win[0]:win[1]], self.path.T[win[0]:win[1]]
        nl = max(1, int(c["ref_look_m"] / (self.path.S[1] - self.path.S[0])))
        J = np.zeros(B)
        n = len(self.blk)
        for k in range(n):
            b = self.blk[k]
            self.model.step(s, Dm[:, b], dm[:, b], self.b_hat, DT)
            if (k + 1) % SAMPLE:
                continue
            d2 = (s["x"][:, None] - P[None, :, 0]) ** 2 + (s["y"][:, None] - P[None, :, 1]) ** 2
            j = np.argmin(d2, axis=1)
            jl = np.minimum(j + nl, len(P) - 1)
            tj = T[j]
            xte = -np.sin(tj) * (s["x"] - P[j, 0]) + np.cos(tj) * (s["y"] - P[j, 1])
            e_psi = wrap(s["psi"] - np.arctan2(P[jl, 1] - s["y"], P[jl, 0] - s["x"]))
            cs, sn = np.cos(s["psi"]), np.sin(s["psi"])
            v_al = (cs * s["u"] - sn * s["v"]) * np.cos(tj) + (sn * s["u"] + cs * s["v"]) * np.sin(tj)
            w = 2.0 if k + 1 == n else 1.0
            J += w * (c["w_psi"] * (e_psi / 0.35) ** 2 + c["w_xte"] * xte ** 2 + c["w_v"] * ((v_al - v_ref) / 0.15) ** 2)
        dD = np.diff(np.c_[np.full(B, self.last[0]), Dm], axis=1)
        dd = np.diff(np.c_[np.full(B, self.last[1]), dm], axis=1)
        return J + c["w_du"] * np.sum((dD / 10.0) ** 2 + (dd / 40.0) ** 2, axis=1)

    def step(self, x, y, psi, r, u, v):
        """One control tick. (x, y, psi) from the localisation, r [deg/s], u, v [m/s] body velocities.
        Returns dict(duty, azimuth, done, xte, remaining)."""
        t0 = time.perf_counter()
        c, nb = self.c, self.nb
        self.i_path, xte, _ = self.path.project(x, y, self.i_path)
        remaining = self.path.length - self.path.S[self.i_path]
        if remaining < 1.5:
            self.last = (0.0, 0.0)
            return dict(duty=0.0, azimuth=0.0, done=True, xte=xte, remaining=remaining)
        ds = self.path.S[1] - self.path.S[0]
        i0 = max(0, self.i_path - 4)
        win = (i0, min(len(self.path.P), i0 + int((c["horizon_s"] * 0.7 + c["ref_look_m"] + 3.0) / ds)))
        d_lo = 0.0 if remaining < 3.0 else c["d_min"]
        d_hi = c["d_max"]
        v_ref = c["cruise_speed"]
        st = dict(x=x, y=y, psi=psi, r=r, u=u, v=v, dl=self.dl_hat, Dl=self.Dl_hat)
        lo = np.r_[np.full(nb, d_lo / 10.0), np.full(nb, -c["delta_max"] / 30.0)]
        hi = np.r_[np.full(nb, d_hi / 10.0), np.full(nb, c["delta_max"] / 30.0)]
        if self.z is None:
            self.z = np.r_[np.full(nb, 0.5 * (d_lo + d_hi) / 10.0), np.zeros(nb)]
        else:
            self.z = np.r_[self.z[1:nb], self.z[nb - 1], self.z[nb + 1:], self.z[-1]]
        cands = [np.clip(self.z, lo, hi)]
        for a in (-1.0, -0.5, 0.0, 0.5, 1.0):
            for Dd in (0.5 * (d_lo + d_hi), d_lo):
                cands.append(np.r_[np.full(nb, Dd / 10.0), np.full(nb, a * c["delta_max"] / 30.0)])
        Jc = self._cost(np.array(cands), st, win, v_ref, d_lo, d_hi)
        z0 = cands[int(np.argmin(Jc))]
        nv, eps = 2 * nb, 1e-3

        def fg(z):
            Z = np.tile(z, (nv + 1, 1))
            Z[1:] += eps * np.eye(nv)
            J = self._cost(Z, st, win, v_ref, d_lo, d_hi)
            return float(J[0]), (J[1:] - J[0]) / eps

        res = minimize(fg, z0, jac=True, method="L-BFGS-B", bounds=list(zip(lo, hi)),
                       options=dict(maxiter=int(c["maxiter"]), ftol=1e-4))
        self.z = res.x if res.fun <= Jc.min() else z0
        D = float(np.clip(self.z[0] * 10.0, d_lo, d_hi))
        dc = float(np.clip(self.z[nb] * 30.0, -c["delta_max"], c["delta_max"]))
        self.last = (D, dc)
        self.solve_ms = 1000.0 * (time.perf_counter() - t0)
        return dict(duty=D, azimuth=dc, done=False, xte=xte, remaining=remaining)
