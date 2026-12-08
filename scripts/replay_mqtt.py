"""Replay a field run through the boat <-> shore MQTT link, on your own broker.

The shore side publishes the MPC commands of the recorded run on ship/<id>/cmd/motor, with the recorded timing.
The boat side subscribes, passes every command through the MotorGate (RC override + 0.6 s watchdog) and publishes
ship/<id>/motor/state at 20 Hz, as the boat does. At the end the script reports the link latency, the loop
rate and what the thruster received.

    mosquitto -p 1883 &                                                    # any MQTT broker
    python scripts/replay_mqtt.py --run 20261104_1352 --speed 4            # 4x faster than real time
    python scripts/replay_mqtt.py --run 20261104_1352 --cut-at 20          # shore stops at 20 s: watch the watchdog
    python scripts/replay_mqtt.py --run 20261104_1352 --rc-manual-at 15    # operator flips RC to manual at 15 s

Needs paho-mqtt (pip install paho-mqtt).
"""
import argparse
import json
import sys
import threading
import time
from pathlib import Path

import numpy as np
import paho.mqtt.client as mqtt

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from advisor_nav.comms import CMD_TIMEOUT_S, MotorGate, from_actuator, to_actuator, topics, validate  # noqa: E402
from advisor_nav.runs import ROOT, load_run  # noqa: E402


def client(name, host, port):
    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=name)
    except AttributeError:                       # paho-mqtt 1.x
        c = mqtt.Client(client_id=name)
    c.connect(host, port, 30)
    c.loop_start()
    return c


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default="20261104_1352")
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--ship", default="3")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed factor")
    ap.add_argument("--duration", type=float, default=None, help="replay only the first N seconds of the run")
    ap.add_argument("--cut-at", type=float, default=None, help="shore stops sending at this run time [s]")
    ap.add_argument("--rc-manual-at", type=float, default=None, help="RC switched to manual at this run time [s]")
    a = ap.parse_args()

    run = load_run(ROOT / "data" / "runs" / a.run)
    T = topics(a.ship)
    t_log, duty, az = run.log["t_s"], run.log["duty_pct"], run.log["azimuth_cmd_deg"]
    t_end = min(t_log[-1], a.duration or t_log[-1])

    gate = MotorGate()
    lock = threading.Lock()
    received, written, states = [], [], []
    t0 = time.monotonic()

    def run_time():
        return (time.monotonic() - t0) * a.speed

    # ---- boat side ----------------------------------------------------------------------------------------------
    def on_cmd(c, u, msg, *rest):
        now = run_time()
        p = validate("cmd_motor", json.loads(msg.payload))
        with lock:
            taken = gate.command(now, p)
        received.append((now, (now - p["_t_run"]) / a.speed * 1000.0, taken))

    boat = client("advisor-boat-demo", a.host, a.port)
    boat.subscribe(T["cmd_motor"], qos=0)
    boat.message_callback_add(T["cmd_motor"], on_cmd)

    stop = threading.Event()

    def boat_loop():
        while not stop.is_set():
            now = run_time()
            manual = a.rc_manual_at is not None and now >= a.rc_manual_at
            with lock:
                gate.update_status(now, running=True, rc_ok=True, fault=False, autonomous=not manual)
                out = gate.tick(now)
                st = gate.state(now, a.ship)
            written.append((now, out))
            states.append(st)
            boat.publish(T["motor_state"], json.dumps(st), qos=0)
            time.sleep(0.05 / a.speed)

    # ---- shore side ---------------------------------------------------------------------------------------------
    shore = client("advisor-shore-demo", a.host, a.port)
    th = threading.Thread(target=boat_loop, daemon=True)
    time.sleep(0.3)
    t0 = time.monotonic()
    th.start()
    print(f"replaying {a.run} ({t_end:.0f} s of run time at {a.speed:g}x) on {a.host}:{a.port}  topic {T['cmd_motor']}")
    sent = 0
    for k in range(len(t_log)):
        if t_log[k] > t_end:
            break
        wait = t_log[k] / a.speed - (time.monotonic() - t0)
        if wait > 0:
            time.sleep(wait)
        if a.cut_at is not None and t_log[k] >= a.cut_at:
            continue
        msg = to_actuator(duty[k], az[k])
        msg["_t_run"] = run_time()                 # demo-only field: lets the boat side measure the link latency
        shore.publish(T["cmd_motor"], json.dumps(msg), qos=0)
        sent += 1
    time.sleep(max(1.0, 2 * CMD_TIMEOUT_S) / a.speed)
    stop.set(); th.join()
    shore.loop_stop(); boat.loop_stop()

    lat = np.array([r[1] for r in received])
    taken = sum(r[2] for r in received)
    print(f"shore sent {sent} commands, boat received {len(received)}, applied {taken}, refused {gate.dropped}")
    if len(lat):
        print(f"link latency (broker round trip on this machine): median {np.median(lat):.1f} ms, p95 {np.percentile(lat, 95):.1f} ms")
    last_cmd = max((r[0] for r in received if r[2]), default=None)
    first_zero = next((t for t, w in written if last_cmd is not None and t > last_cmd and w == (0.0, 0.0)), None)
    if a.cut_at is not None and first_zero is not None:
        print(f"shore stopped at {a.cut_at:.1f} s; last command at {last_cmd:.2f} s; thruster zeroed by the watchdog "
              f"at {first_zero:.2f} s ({first_zero - last_cmd:.2f} s later, timeout {CMD_TIMEOUT_S} s)")
    if a.rc_manual_at is not None:
        print(f"RC switched to manual at {a.rc_manual_at:.1f} s: last command applied at {last_cmd:.2f} s, thruster at 0 "
              f"from {first_zero:.2f} s; gate: {states[-1]['gate']['reason']!r}")
    nz = [w for _, w in written if w and any(w)]
    if nz:
        D, d = from_actuator({"drive": np.mean([w[0] for w in nz]), "rudder": np.mean([w[1] for w in nz])})
        print(f"thruster received {len(nz)} non-zero outputs at 20 Hz (mean duty {D:.1f} %, mean azimuth {d:+.1f} deg)")

if __name__ == "__main__":
    main()
