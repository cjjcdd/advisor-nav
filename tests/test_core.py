import numpy as np
import pytest

from advisor_nav import model as model_loader
from advisor_nav.comms import MotorGate, from_actuator, to_actuator, topics, validate
from advisor_nav.model import AdvisorModel
from advisor_nav.mpc import PathMPC
from advisor_nav.offset import estimate_offset
from advisor_nav.path import Path
from advisor_nav.runs import load_runs, score


def test_xte_sign_and_progress():
    p = Path([[0, 0], [10, 0]])
    _, e, t = p.project(5.0, 0.5)
    assert e > 0 and abs(e - 0.5) < 1e-9 and abs(t) < 1e-9          # left of a path heading +x is positive


needs_model = pytest.mark.skipif(not model_loader.available(),
                                 reason="identified model is classified (set ADVISOR_MODEL to run)")


@needs_model
def test_positive_azimuth_turns_counter_clockwise():
    m = AdvisorModel()
    s = dict(x=0.0, y=0.0, psi=0.0, r=0.0, u=0.0, v=0.0, dl=0.0, Dl=0.0)
    for _ in range(200):
        m.step(s, 20.0, 30.0)
    assert s["r"] > 3.0 and s["psi"] > 0.5 and s["u"] > 0.1


@needs_model
def test_mpc_holds_a_straight_line():
    path = Path([[0, 0], [12, 0]])
    m, mpc = AdvisorModel(), PathMPC(Path([[0, 0], [12, 0]]), maxiter=4)
    s = dict(x=0.0, y=1.0, psi=0.0, r=0.0, u=0.2, v=0.0, dl=0.0, Dl=0.0)
    for _ in range(800):
        mpc.observe(s["u"], s["r"])
        out = mpc.step(s["x"], s["y"], s["psi"], s["r"], s["u"], s["v"])
        if out["done"]:
            break
        m.step(s, out["duty"], out["azimuth"])
    assert out["done"]
    assert abs(path.project(s["x"], s["y"], len(path.P) - 1)[1]) < 0.5


@needs_model
def test_offset_estimator_recovers_a_known_offset():
    rng = np.random.default_rng(1)
    m = AdvisorModel()
    t = np.arange(0, 120, 0.1)
    az = 40 * np.sin(2 * np.pi * t / 25) + 10 * rng.standard_normal(len(t))
    duty = np.full_like(t, 20.0)
    s = dict(x=0.0, y=0.0, psi=0.0, r=0.0, u=0.0, v=0.0, dl=0.0, Dl=0.0)
    psi, u = [], []
    for k in range(len(t)):
        psi.append(s["psi"]); u.append(np.hypot(s["u"], s["v"]))
        m.step(s, duty[k], az[k] + 15.0)
    g, *_ = estimate_offset(t, np.array(psi), duty, az, np.array(u))
    assert abs(g - 15.0) <= 2.0


def test_sample_runs_reproduce_reported_numbers():
    rows = {}
    for r in load_runs():
        L = r.log
        rows[r.name], _ = score(L["t_s"], L["x_m"], L["y_m"], L["psi_rad"], r.path, L["duty_pct"])
    assert len(rows) == 4 and all(m["completed"] for m in rows.values())
    assert abs(rows["20261104_1352"]["xte_rms"] - 0.64) < 0.02
    assert abs(rows["20261104_1410"]["xte_rms"] - 1.64) < 0.02


def test_actuator_units_round_trip():
    msg = validate("cmd_motor", to_actuator(25.0, -54.0))
    assert msg == {"drive": 50.0, "rudder": -60.0}
    assert from_actuator(msg) == (25.0, -54.0)
    assert topics(3)["cmd_motor"] == "ship/3/cmd/motor"


def test_gate_watchdog_and_rc_override():
    g = MotorGate()
    assert g.tick(0.0) is None                                  # never commanded: actuators left to the RC
    g.update_status(0.0, running=True, rc_ok=True, fault=False, autonomous=False)
    assert not g.command(0.0, {"drive": 50, "rudder": 10})      # RC not in autonomous: refused
    assert g.dropped == 1
    g.update_status(0.1, running=True, rc_ok=True, fault=False, autonomous=True)
    assert g.command(0.1, {"drive": 50, "rudder": 10})
    assert g.tick(0.5) == (50.0, 10.0)
    g.update_status(0.6, running=True, rc_ok=True, fault=False, autonomous=True)
    assert g.tick(0.75) == (0.0, 0.0)                           # 0.65 s without a command: watchdog stops the thruster
    g.command(0.8, {"drive": 30, "rudder": 0})
    g.update_status(0.85, running=True, rc_ok=False, fault=False, autonomous=True)
    assert g.tick(0.9) == (0.0, 0.0)                            # RC link lost: stop
