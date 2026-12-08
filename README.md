<div align="center">

# advisor-nav

**Embedded side of an indoor autonomous boat: sensor buses, MQTT link, a 10 Hz MPC loop with a fail-safe
command gate, and four real path-following runs**

[What it does](#what-it-does) · [Quickstart](#quickstart) · [Field runs](#field-runs) · [Communication](#communication-structure) · [Real-time behaviour](#real-time-behaviour) · [Azimuth offset](#why-the-error-grows-the-azimuth-zero-offset) · [Data](#data)

</div>

<p align="center"><img src="docs/figures/field_runs.png" width="100%"></p>

`advisor-nav` is the part of the BLM4021 *Embedded Systems* project
**"Jetson ile Indoor Gemi Lokalizasyonu ve Otonom Gemi Sürüşü"** (Yildiz Technical University, 2026–27 Fall)
that is presented in class: how a Jetson-based boat streams its sensors, how commands come back over the network,
what protects the boat when they don't, and what four real autonomous runs look like.

> [!NOTE]
> **Work in progress, shared with permission.** This is a reduced, public slice of an ongoing industrial project.
> It contains four sample runs and the communication structure. The boat's identified model is **classified**:
> its parameters are pulled at runtime from a private source and are not in this repository (see
> [`advisor_nav/model.py`](advisor_nav/model.py)). Everything except the model-based offset analysis runs without it.

## What it does

The boat is **Advisor**, a ~2 m catamaran with **one azimuth thruster** at the stern. Its only two inputs are the
direction of the thruster (±54°) and its thrust (duty %). Indoors there is no GNSS, so the boat is localised by
**ultra-wideband (UWB) ranging** to nine anchors around the 33 × 29 m YTU MARINE basin, fused with an **IMU**.

The task is **reference-path tracking**. An operator draws a path (dashed above), and the boat must follow it, at
about 0.3 m/s, from where it starts to the end of the path, with nobody on the remote control.

```
  BNO055 ──I²C──┐                         ┌─────────── shore computer, 10 Hz ───────────┐
                ├─► Jetson ──MQTT─────────► │ UWB + IMU estimate ─► MPC (duty, azimuth) │
 2× UWB ──USB───┘     ▲                    └──────────────────────────┬──────────────────┘
                      └──────────────── MQTT cmd/motor ◄──────────────┘
                      │
               command gate + 0.6 s watchdog ──Ethernet──► actuator runtime ──► servo + thruster
                      ▲                                          ▲
                      └──────────── RC transmitter (always wins) ┘
```

Every 0.1 s, the **model-predictive controller (MPC)** predicts the boat 10 s ahead and tries many thrust and
azimuth sequences. It picks the one that keeps the boat closest to the path and pointing along it, sends only its
first step, and starts again at the next tick.

## Quickstart

```bash
git clone <this-repo> && cd advisor-nav
pip install -r requirements.txt                       # numpy, scipy, matplotlib, paho-mqtt, pytest

python scripts/field_report.py                        # score the 4 runs, loop timing, figures            (~3 s)
pytest -q                                             # path metrics, units, command gate                  (< 1 s)

mosquitto -p 1883 &                                   # any MQTT broker
python scripts/replay_mqtt.py --run 20261104_1352 --speed 4             # replay a run over the real topics
python scripts/replay_mqtt.py --run 20261104_1352 --cut-at 20           # shore goes silent: the watchdog stops the thruster
python scripts/replay_mqtt.py --run 20261104_1352 --rc-manual-at 15     # RC to manual: commands are refused
```

Output of the last two on a laptop:

```
shore stopped at 20.0 s; last command at 19.91 s; thruster zeroed by the watchdog at 20.52 s (0.61 s later, timeout 0.6 s)
RC switched to manual at 15.0 s: last command applied at 14.97 s, thruster at 0 from 15.01 s; gate: 'RC not in autonomous'
```

## Field runs

Four MPC runs with the same controller settings, recorded on 2026-11-04 in the YTU MARINE basin, all in real time
on the boat. *Cross-track error (XTE)* is the signed lateral distance from the boat to the reference path. *Heading
error* is the boat heading minus the path direction. Both are computed by `scripts/field_report.py` from the
logged pose and the logged path.

| Run | Path | Length | Duration | Completed | XTE RMS | XTE p95 | ≤ 1 m of the path | Heading RMS |
|---|---|---|---|---|---|---|---|---|
| 13:52 | rounded loop | 47.2 m | 146 s | ✔ (97 %) | **0.64 m** | 1.26 m | 86 % | 18° |
| 14:00 | rounded square | 71.0 m | 240 s | ✔ (98 %) | **1.23 m** | 3.07 m | 70 % | 29° |
| 14:06 | spiral | 57.5 m | 179 s | ✔ (97 %) | **0.89 m** | 1.91 m | 74 % | 23° |
| 14:10 | figure-eight | 53.5 m | 176 s | ✔ (97 %) | **1.64 m** | 4.36 m | 69 % | 28° |

All four runs reached the end of their path: a run stops automatically when less than 1.5 m of the path is
left, which is why progress reads 97–98 %. The boat moved at 0.31 m/s on average. The largest errors come right
after the start (the boat starts at rest, often pointing away from the path) and on the tight turns.

<p align="center"><img src="docs/figures/field_timeseries.png" width="100%"></p>

## Communication structure

The full description, with bus parameters, payloads and sequence diagrams, is in
**[docs/COMMUNICATION.md](docs/COMMUNICATION.md)**. The message formats and the boat-side gate are in
[`advisor_nav/comms.py`](advisor_nav/comms.py).

```mermaid
flowchart LR
  subgraph Boat["Advisor"]
    IMU["BNO055 IMU"] -- "I²C 0x28 · 100 Hz" --> J["Jetson Orin Nano"]
    UWB["2× DWM1001 UWB tags<br/>bow + stern"] -- "USB-serial 115200 Bd<br/>~7 rounds/s per tag" --> J
    J -- "Ethernet · 20 Hz" --> ACT["actuator runtime<br/>(Raspberry Pi soft-PLC)"]
    ACT --> SRV["azimuth servo"] & ESC["thruster driver"]
    RC["RC receiver"] --> ACT
  end
  J <== "network · MQTT QoS 0" ==> BRK[("broker")]
  BRK <==> PC["shore computer<br/>estimator + MPC"]
```

| Topic | Direction | Rate | Content |
|---|---|---|---|
| `ship/<id>/imu/data` | boat → shore | 100 Hz | orientation, accelerations, rates, calibration state |
| `ship/<id>/uwb/ranging/<tag>/<anchor>` | boat → shore | ≈ 130 msg/s | one range, with the tag's own measurement clock |
| `ship/<id>/motor/state` | boat → shore | 20 Hz | gate open/closed and why, last output, command age |
| `ship/<id>/cmd/motor` | shore → boat | 10 Hz | `{"drive": 2·duty, "rudder": azimuth / 0.9°}` |
| `ship/<id>/cmd/plc/start` · `stop` | shore → boat | on demand | start / stop the actuator program |

**Fail-safe.** On the boat, a command reaches the thruster only while the actuator program runs, the RC link is
alive, there is no driver fault and the RC switches are set to *autonomous*. If no command arrives for **0.6 s**,
both outputs go to zero, and a boat nobody has commanded is never written to. A human on the RC transmitter
therefore always has the last word.

## Real-time behaviour

<p align="center"><img src="docs/figures/timing.png" width="90%"></p>

| | 13:52 | 14:00 | 14:06 | 14:10 |
|---|---|---|---|---|
| achieved loop rate (target 10 Hz) | 9.27 Hz | 9.46 Hz | 9.72 Hz | 9.19 Hz |
| tick period median / p95 / max | 103 / 157 / 235 ms | 102 / 156 / 238 ms | 101 / 154 / 251 ms | 103 / 157 / 234 ms |
| MPC solves over 100 ms | 43 % | 36 % | 27 % | 21 % |

The solver time is bimodal. Either the optimiser converges in 5–25 ms, or it runs into its 90 ms budget and
returns the best plan found so far, finishing at 95–110 ms. Those overruns stretch some ticks to ~150 ms, so the
loop runs at 9.2–9.7 Hz instead of 10 Hz. The longest gap between two commands in all four runs was **251 ms**,
less than half the 600 ms watchdog, so the thruster never stopped on a timeout. The obvious next step is a solver
with a hard deadline, or moving the solve onto the Jetson next to the actuators.

## Why the error grows: the azimuth zero offset

In the time series above, the azimuth command sits on a limit for 60–69 % of the moving time, **almost always
the −54° (starboard) one** (54–64 %). The thrust is at its 25 % maximum for 70–81 % of the time. A controller
that is mostly saturated is a sign that something it does not know is pushing the boat.

The azimuth angle is **not measured** on this boat. A geared servo turns the thruster to the commanded angle, and
if its mechanical zero has slipped, the real angle is *command + g* for an unknown offset g. `advisor_nav/offset.py`
estimates g per run from the logs alone: it finds the g for which the boat's model, driven by the logged commands,
best reproduces the yaw rate measured from the heading.

<p align="center"><img src="docs/figures/offset.png" width="90%"></p>

| Run | 13:52 | 14:00 | 14:06 | 14:10 |
|---|---|---|---|---|
| estimated offset g | +12° | +14° | +18° | +21° |

The offset is positive in every run and **grows run after run**. A positive offset turns the boat to port when the
controller asks for straight ahead, so the MPC holds the azimuth near its starboard limit. That leaves little
steering margin for the turns. After 14:10 the offset shifted further, which was confirmed with the team, so the
four runs above are the valid runs of that day. The absolute values carry a few degrees of uncertainty; the trend
is the robust result. The planned fix is a measured azimuth readback.

*This analysis needs the classified model. Without it, `field_report.py` uses the stored results in
`results/offset_estimates.csv`.*

## How the controller works

[`advisor_nav/mpc.py`](advisor_nav/mpc.py). Horizon 10 s, prediction step 0.1 s, inputs held over five blocks
(1, 1, 2, 3, 3 s), which gives 10 decision variables. The cost is sampled every 0.5 s:

$$J=\sum_k w_\psi\Big(\tfrac{e_\psi}{20^\circ}\Big)^2 + w_{xte}\,xte^2 + w_v\Big(\tfrac{v-v_{ref}}{0.15}\Big)^2 \;+\; w_{\Delta u}\sum\Big(\tfrac{\Delta D}{10}\Big)^2+\Big(\tfrac{\Delta\delta}{40^\circ}\Big)^2$$

with `w_ψ = 1, w_xte = 0.5, w_v = 0.15, w_Δu = 0.05`, `8 ≤ D ≤ 25 %`, `|δ| ≤ 54°`. Here e_ψ is measured towards a
point 2 m ahead on the path. The solver is L-BFGS-B (SciPy) with a finite-difference gradient computed in one
vectorised prediction, warm-started from the shifted previous plan and 10 constant guesses, with at most 14
iterations. The prediction uses the identified model, which is loaded at runtime (classified, not included).

## Repository layout

```
advisor_nav/   comms.py (topics, messages, units, MotorGate) · path.py (projection, XTE) · runs.py (load + score)
               mpc.py (controller) · model.py (runtime loader for the classified model) · offset.py
data/runs/     the 4 field runs: run.json (reference path, MPC settings) + log.csv (10 Hz pose and commands)
configs/       ytu_pool.json (UWB anchor survey)
docs/          COMMUNICATION.md · figures/
scripts/       field_report.py · replay_mqtt.py
tests/         test_core.py
results/       field_metrics.csv · offset_estimates.csv
```

## Data

`data/runs/<date>_<HHMM>/log.csv` has one row per control tick:

| column | unit | meaning |
|---|---|---|
| `t_s` | s | time since the start of the run |
| `x_m`, `y_m` | m | position in the basin frame of `configs/ytu_pool.json` (UWB + IMU estimate) |
| `psi_rad` | rad | heading, ENU (0 = +x, counter-clockwise positive) |
| `speed_mps` | m/s | speed over ground |
| `duty_pct`, `azimuth_cmd_deg` | %, deg | the two commands sent by the MPC |
| `solve_ms` | ms | MPC solve time of that tick |

`run.json` holds the reference path, the MPC settings and the start time. Only these fields are published. The
four runs are shared for teaching, with permission, and no other recordings are included.

## Citation

```bibtex
@misc{depeharman2026advisornav,
  author = {Depeharman, Ceyda},
  title  = {advisor-nav: embedded communication and MPC path following of an indoor single-azimuth-thruster catamaran},
  year   = {2026},
  note   = {BLM4021 Embedded Systems project, Yildiz Technical University}
}
```

## License

MIT, see [LICENSE](LICENSE).

## Acknowledgements

The YTU MARINE Research Center staff, for the basin.
