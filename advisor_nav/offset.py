"""Post-hoc estimate of the azimuth zero offset of one run.

The azimuth angle is not measured on the boat. If the thruster's real angle is (command + g), the identified model
driven by the logged commands should reproduce the measured yaw rate best at that g. We scan g on a grid, drive the
model with the logged duty, (azimuth command + g) and the logged speed, and compare its yaw rate with the yaw rate
obtained from the logged heading. The model's own yaw bias is kept as it is: in closed-loop data an angle offset and
a constant bias trade off against each other, so the absolute value carries an uncertainty of a few degrees. The
trend between runs is the robust part.

Needs the (private) identified model, see model.py.
"""
import numpy as np

from .model import AdvisorModel


def measured_yaw_rate(t, psi, half_window=5):
    """Centred difference of the unwrapped heading over 2*half_window samples [deg/s]."""
    psi = np.unwrap(psi)
    k = half_window
    r = np.full_like(t, np.nan)
    r[k:-k] = np.degrees((psi[2 * k:] - psi[:-2 * k]) / (t[2 * k:] - t[:-2 * k]))
    return r


def predicted_yaw_rate(t, duty, az_cmd, speed, g, model):
    """Yaw rate of the model driven by the logged commands, azimuth shifted by g, surge speed held at the logged one."""
    s = dict(x=0.0, y=0.0, psi=0.0, r=0.0, u=0.0, v=0.0, dl=0.0, Dl=0.0)
    out = np.empty_like(t)
    for i in range(len(t)):
        j = max(i - 1, 0)                      # the command sent at the previous tick acts now
        dt = 0.1 if i == 0 else min(t[i] - t[i - 1], 0.3)
        s["u"], s["v"] = speed[i], 0.0
        model.step(s, duty[j], az_cmd[j] + g, 0.0, dt)
        out[i] = s["r"]
    return out


def estimate_offset(t, psi, duty, az_cmd, speed, grid=np.arange(-40.0, 40.1, 1.0), model=None, min_duty=5.0):
    """Returns (best offset [deg], rms yaw-rate error at best [deg/s], rms at zero offset, (grid, rms curve))."""
    model = model or AdvisorModel()
    rm = measured_yaw_rate(t, psi)
    ok = np.isfinite(rm) & (duty > min_duty)
    curve = np.array([np.sqrt(np.mean((predicted_yaw_rate(t, duty, az_cmd, speed, g, model)[ok] - rm[ok]) ** 2))
                      for g in grid])
    i = int(np.argmin(curve))
    i0 = int(np.argmin(np.abs(grid)))
    return float(grid[i]), float(curve[i]), float(curve[i0]), (grid, curve)
