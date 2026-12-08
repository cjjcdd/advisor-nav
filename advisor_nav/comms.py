"""Communication layer of the Advisor: MQTT topics, message formats, actuator units and the boat-side motor gate.

Everything that crosses the boat <-> shore link is a JSON message on an MQTT topic below `ship/<id>/`
(QoS 0, no retained messages). See docs/COMMUNICATION.md for the full picture.

    boat -> shore   ship/<id>/imu/data                     BNO055 sample, 100 Hz
                    ship/<id>/uwb/ranging/<tag>/<anchor>   one UWB range, ~7 rounds/s per tag
                    ship/<id>/motor/state                  actuator snapshot + gate state, 20 Hz
    shore -> boat   ship/<id>/cmd/motor                    {"drive", "rudder"}, 10 Hz while a controller runs
                    ship/<id>/cmd/plc/start | stop         start / stop the actuator program
"""
import math
from dataclasses import dataclass, field

# ---- topics -------------------------------------------------------------------------------------------------------


def topics(ship_id):
    root = f"ship/{ship_id}"
    return dict(
        imu=f"{root}/imu/data",
        uwb_range=f"{root}/uwb/ranging/{{tag}}/{{anchor}}",
        uwb_range_all=f"{root}/uwb/ranging/#",
        motor_state=f"{root}/motor/state",
        cmd_motor=f"{root}/cmd/motor",
        plc_start=f"{root}/cmd/plc/start",
        plc_stop=f"{root}/cmd/plc/stop",
    )


# ---- message formats (field -> meaning); validate() checks the required fields ------------------------------------

SCHEMAS = {
    "imu": {
        "ship_id": "ship number", "yaw": "deg, clockwise positive", "pitch": "deg", "roll": "deg",
        "accel": "[ax, ay, az] m/s^2", "gyro": "[gx, gy, gz] deg/s", "mag": "[mx, my, mz] uT",
        "quat": "[w, x, y, z]", "cal": "[sys, gyr, acc, mag] calibration 0..3",
        "timestamp_capture": "Unix time of the I2C read [s]",
    },
    "uwb_range": {
        "ship_id": "ship number", "tag_label": "e.g. T07 (bow) / T06 (stern)", "anchor_label": "A01..A09",
        "range_m": "two-way-ranging distance [m]", "rssi": "estimated signal level [dBm]",
        "timestamp_sent": "tag clock at the measurement [us]", "timestamp_received": "Jetson time at reception [s]",
    },
    "cmd_motor": {
        "drive": "thrust, actuator units 0..100 (= 2 x duty %)",
        "rudder": "azimuth angle, actuator units -100..100 (= angle / 0.9 deg), + = counter-clockwise yaw",
    },
    "motor_state": {
        "ship_id": "ship number", "t": "Jetson time [s]", "gate": "{open: bool, reason: str}",
        "written": "[drive, rudder] last values given to the actuators, or null", "cmd_age_s": "age of the last command [s]",
        "dropped": "commands refused while the gate was closed",
    },
}


def validate(kind, msg):
    missing = [k for k in SCHEMAS[kind] if k not in msg]
    if missing:
        raise ValueError(f"{kind}: missing {missing}")
    return msg


# ---- actuator units -----------------------------------------------------------------------------------------------

DEG_PER_RUDDER_UNIT = 0.9          # +-100 actuator units = +-90 deg of azimuth
LIMIT = 100.0


def to_actuator(duty_pct, azimuth_deg):
    """Controller units (duty %, azimuth deg) -> the cmd/motor payload."""
    return {"drive": round(max(0.0, min(LIMIT, 2.0 * duty_pct)), 2),
            "rudder": round(max(-LIMIT, min(LIMIT, azimuth_deg / DEG_PER_RUDDER_UNIT)), 2)}


def from_actuator(msg):
    return msg["drive"] / 2.0, msg["rudder"] * DEG_PER_RUDDER_UNIT


# ---- boat-side motor gate -----------------------------------------------------------------------------------------

CMD_TIMEOUT_S = 0.6     # no command for this long -> both outputs 0
STALE_S = 1.0           # actuator readings older than this cannot open the gate


@dataclass
class MotorGate:
    """The rule that decides what reaches the thruster. A command is applied only while the gate is open:
    actuator program running, RC link alive, no driver fault, RC switches in AUTONOMOUS. A human on the RC
    transmitter therefore always wins. If commands stop for CMD_TIMEOUT_S, or the gate closes, both outputs go to 0."""

    status: dict = field(default_factory=dict)     # {"running", "rc_ok", "fault", "autonomous", "t"}
    cmd: tuple = (0.0, 0.0)
    cmd_t: float = None
    written: tuple = None
    dropped: int = 0

    def update_status(self, now, running, rc_ok, fault, autonomous):
        self.status = dict(running=running, rc_ok=rc_ok, fault=fault, autonomous=autonomous, t=now)

    def gate(self, now):
        s = self.status
        if not s or now - s["t"] > STALE_S:
            return False, "no fresh actuator status"
        for ok, why in ((s["running"], "program stopped"), (s["rc_ok"], "RC link lost"),
                        (not s["fault"], "driver fault"), (s["autonomous"], "RC not in autonomous")):
            if not ok:
                return False, why
        return True, "open"

    def command(self, now, msg):
        drive, rudder = float(msg["drive"]), float(msg["rudder"])
        if not (math.isfinite(drive) and math.isfinite(rudder)):
            raise ValueError("non-finite command")
        if not self.gate(now)[0]:
            self.dropped += 1
            return False
        self.cmd = (max(-LIMIT, min(LIMIT, drive)), max(-LIMIT, min(LIMIT, rudder)))
        self.cmd_t = now
        return True

    def tick(self, now):
        """Called every 50 ms. Returns what the actuators get now, or None if they are left alone
        (a boat nobody has commanded is never written, so the RC keeps full control)."""
        is_open, _ = self.gate(now)
        if self.cmd_t is None:
            return None
        if not is_open or now - self.cmd_t > CMD_TIMEOUT_S:
            self.written = (0.0, 0.0)
        else:
            self.written = self.cmd
        return self.written

    def state(self, now, ship_id):
        is_open, why = self.gate(now)
        return {"ship_id": ship_id, "t": now, "gate": {"open": is_open, "reason": why},
                "written": list(self.written) if self.written else None,
                "cmd_age_s": None if self.cmd_t is None else round(now - self.cmd_t, 3), "dropped": self.dropped}
