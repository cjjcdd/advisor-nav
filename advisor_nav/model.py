"""Prediction model of the Advisor, loaded at runtime.

The MPC predicts the boat with its identified manoeuvring model. The model and its parameters are classified and are
NOT part of this repository: they are pulled at runtime from a private module, whose path is given by the environment
variable ADVISOR_MODEL (a .py file that defines `AdvisorModel`).

Interface the private module provides (all methods vectorised over a batch of states):

    AdvisorModel().step(s, D, delta_c, b=0.0, dt=0.1)  advance state dict `s` in place and return it
        s = {x, y [m, basin frame], psi [rad, ENU], r [deg/s], u, v [m/s, body], dl [deg, azimuth], Dl [%, duty]}
        D: thrust duty [%], delta_c: azimuth command [deg, + = counter-clockwise yaw], b: yaw-rate bias [deg/s]
    AdvisorModel().r_ss(u, dl, Dl, b=0.0)              quasi-steady yaw rate [deg/s] for speed, azimuth and duty
    AdvisorModel().p                                   dict with at least the lag constants "Td" and "Tdelta" [s]
"""
import importlib.util
import os


class ModelUnavailable(RuntimeError):
    pass


def available():
    path = os.environ.get("ADVISOR_MODEL", "")
    return bool(path) and os.path.isfile(path)


def AdvisorModel(*args, **kwargs):
    path = os.environ.get("ADVISOR_MODEL", "")
    if not path or not os.path.isfile(path):
        raise ModelUnavailable("The identified Advisor model is classified and not included. "
                               "Set ADVISOR_MODEL=/path/to/advisor_model.py (private) to run the MPC or the offset analysis.")
    spec = importlib.util.spec_from_file_location("advisor_private_model", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.AdvisorModel(*args, **kwargs)
