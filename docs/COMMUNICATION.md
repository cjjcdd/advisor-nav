# Communication structure of the Advisor

How the sensors, the Jetson, the shore computer and the actuators talk to each other: buses, topics, messages,
rates, timing and the safety rules. The code that implements the shore↔boat message formats and the boat-side
command gate is [`advisor_nav/comms.py`](../advisor_nav/comms.py), and
[`scripts/replay_mqtt.py`](../scripts/replay_mqtt.py) runs it on a real MQTT broker.

## 1. Physical layer

```mermaid
flowchart LR
  subgraph Boat["On the boat"]
    IMU["BNO055 IMU<br/>(9-axis, on-chip fusion)"] -- "I²C, addr 0x28<br/>40-pin header pins 27/28" --> J["Jetson Orin Nano"]
    T1["DWM1001 UWB tag T07 (bow)"] -- "USB serial, 115200 Bd" --> J
    T2["DWM1001 UWB tag T06 (stern)"] -- "USB serial, 115200 Bd" --> J
    J -- "Ethernet (on-board LAN)" --> RPI["Raspberry Pi<br/>soft-PLC runtime"]
    RPI --> SERVO["azimuth servo<br/>(geared, angle command)"]
    RPI --> ESC["thruster driver<br/>(duty command)"]
    RC["RC receiver"] --> RPI
  end
  A["9 UWB anchors<br/>around the basin"] <-. "UWB two-way ranging" .-> T1 & T2
  J <== "network, MQTT" ==> BRK[("MQTT broker")]
  BRK <== "MQTT" ==> PC["Shore computer<br/>estimator + MPC + console"]
```

| Link | Bus | Rate | Notes |
|---|---|---|---|
| BNO055 → Jetson | I²C, 7-bit address 0x28 | read and published at 100 Hz | NDOF mode (accelerometer, gyroscope and magnetometer fused on the chip); the chip resets itself on a power glitch, so a sample of all zeros is detected and the mode is set again |
| UWB tags → Jetson | USB-serial (CDC), 115200 Bd | ~7.2 ranging rounds/s per tag, ~9 anchors per round | each tag ranges to the anchors by two-way ranging (TWR) and prints the ranges with its own microsecond clock |
| UWB anchors | radio (channel 5, 6.5 GHz) | – | 9 anchors at surveyed positions: four low ones near the basin corners (~2.2 m above the floor) and five on the roof structure (~7 m) |
| Jetson ↔ broker ↔ shore | MQTT over TCP/IP (pool network), QoS 0 | see §2 | JSON payloads |
| Jetson → actuator runtime | on-board Ethernet | 20 Hz | the actuator controller is not reachable from the shore network; only the Jetson talks to it |
| RC receiver → actuator runtime | RC link | – | the operator's switches decide whether the autonomous commands are allowed at all |

## 2. MQTT topics

All topics live below `ship/<id>/` (the Advisor is ship 3). QoS 0 everywhere: a late sensor sample or command is
worthless, so nothing is queued or retransmitted. Instead, every consumer checks the age of what it receives.

| Topic | Direction | Rate | Payload |
|---|---|---|---|
| `ship/<id>/imu/data` | boat → shore | 100 Hz | `{ship_id, yaw, pitch, roll, accel[3], gyro[3], mag[3], quat[4], cal[4], timestamp_capture}` |
| `ship/<id>/uwb/ranging/<tag>/<anchor>` | boat → shore | ~7 rounds/s × ~9 anchors × 2 tags ≈ 130 msg/s | `{ship_id, tag_label, anchor_label, range_m, rssi, timestamp_sent, timestamp_received}` |
| `ship/<id>/motor/state` | boat → shore | 20 Hz | `{ship_id, t, gate:{open, reason}, written:[drive, rudder], cmd_age_s, dropped}` |
| `ship/<id>/cmd/motor` | shore → boat | 10 Hz while a controller runs | `{drive, rudder}` |
| `ship/<id>/cmd/plc/start`, `…/stop` | shore → boat | on demand | start / stop the actuator program (stop zeroes both outputs first) |

Example messages (illustrative values; the command is the one the MPC sent at the second tick of the 13:52 run):

```json
ship/3/uwb/ranging/T07/A03   {"ship_id": 3, "tag_label": "T07", "anchor_label": "A03", "range_m": 8.412, "rssi": -79.3,
                              "timestamp_sent": 1834127730, "timestamp_received": 1793789576.071}
ship/3/cmd/motor             {"drive": 50.0, "rudder": -60.0}
ship/3/motor/state           {"ship_id": 3, "t": 1793789576.12, "gate": {"open": true, "reason": "open"},
                              "written": [50.0, -60.0], "cmd_age_s": 0.04, "dropped": 0}
```

**Actuator units.** The controller works in thrust duty D [%] and azimuth angle δ [deg]. On the wire:
`drive = 2·D` (0…100) and `rudder = δ / 0.9` (±100 units = ±90°; a positive value turns the bow counter-clockwise).
The MPC limits δ to ±54°, i.e. ±60 units, and D to 8…25 %, i.e. drive 16…50.

## 3. Time stamps

Each UWB range carries two clocks. `timestamp_received` is the Jetson's time when the line was read, and
`timestamp_sent` is the tag's own microsecond counter at the measurement. The 32-bit counter wraps around, so the
Jetson unwraps it into a monotonic value. The serial link delivers ranges in bursts, so the arrival time is not the
measurement time. The shore-side estimator therefore integrates on the measurement stamps, not on the arrival
order. IMU samples carry the Unix time of the I²C read (`timestamp_capture`).

## 4. The control loop and its timing

```mermaid
sequenceDiagram
  participant S as Sensors (IMU, UWB)
  participant J as Jetson
  participant B as MQTT broker
  participant P as Shore: estimator + MPC
  participant A as Actuators (via on-board LAN)
  loop every 10 ms (IMU) / ~140 ms (UWB round)
    S->>J: I²C read / USB-serial line
    J->>B: imu/data, uwb/ranging/…
    B->>P: same
  end
  loop every 100 ms
    P->>P: state estimate x, y, ψ, r
    P->>P: MPC solve (≤ 90 ms budget)
    P->>B: cmd/motor {drive, rudder}
    B->>J: same
    J->>A: write if gate open (refreshed every 0.25 s)
  end
  loop every 50 ms
    A->>J: actuator status (program, RC, fault, switches)
    J->>B: motor/state
  end
```

Measured in the four field runs (`scripts/field_report.py`, `docs/figures/timing.png`):

| | 13:52 | 14:00 | 14:06 | 14:10 |
|---|---|---|---|---|
| achieved loop rate (target 10 Hz) | 9.27 Hz | 9.46 Hz | 9.72 Hz | 9.19 Hz |
| tick period median / p95 / max | 103 / 157 / 235 ms | 102 / 156 / 238 ms | 101 / 154 / 251 ms | 103 / 157 / 234 ms |
| ticks later than 150 ms | 12 % | 10 % | 8 % | 15 % |
| MPC solves over 100 ms | 43 % | 36 % | 27 % | 21 % |

The solve time is bimodal (figure). Either L-BFGS-B converges in 5–25 ms, or it runs into the 90 ms budget and
returns the best iterate, finishing at 95–110 ms because the budget is only checked between solver evaluations. Those ticks
push the period to ~150 ms. The longest gap between two commands, 251 ms, stays well below the 600 ms watchdog, so
the thruster was never stopped by a timeout in these runs. The sensor-to-estimate delay of the shore-side fusion
is about 0.2 s (network + broker + filter).

## 5. Safety rules on the boat

Implemented in [`MotorGate`](../advisor_nav/comms.py) and tested in [`tests/test_core.py`](../tests/test_core.py):

1. **Gate.** A command reaches the actuators only while the actuator program runs, the RC link is alive, the driver
   reports no fault, and the RC switches are in *autonomous*. A human on the RC transmitter always wins. Commands
   received while the gate is closed are refused and counted (`dropped`).
2. **Watchdog.** If no command arrives for 0.6 s, both outputs are set to 0. The same happens when the gate closes,
   when the actuator controller is lost, and when the service stops.
3. **Hands off.** A boat that nobody has commanded is never written to, so the RC keeps full control.
4. **Stale data.** Actuator status older than 1 s counts as "gate closed".

`python scripts/replay_mqtt.py --cut-at 20` shows rule 2 (the thruster is zeroed 0.6 s after the last command), and
`--rc-manual-at 15` shows rule 1 (commands are refused from 15 s).
