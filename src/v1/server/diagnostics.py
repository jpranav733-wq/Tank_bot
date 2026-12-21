"""Automatic part-level fault and warning diagnosis for the rover digital twin."""

from dataclasses import dataclass, field


# Keep these limits aligned with the existing controller profile in hardware_config.h.
BATTERY_CUTOFF_V = 21.4
BATTERY_WARNING_V = 22.2

# Bitmask constants shared with ESP32 TLM frames.
FAULT_LEFT_DRIVER = 1 << 0
FAULT_RIGHT_DRIVER = 1 << 1
FAULT_CONVEYOR_DRIVER = 1 << 2
FAULT_ELEVATOR_DRIVER = 1 << 3
FAULT_HARDWARE_ESTOP = 1 << 4
FAULT_ESP32_WATCHDOG = 1 << 5
FAULT_POWER_RAIL = 1 << 6
FAULT_ACTUATOR_DRIVER = 1 << 7


@dataclass
class Diagnostics:
    """Evaluates telemetry mismatches, electrical limits, and link/hardware faults."""

    stall_delay: float = 0.45
    _timers: dict[str, float] = field(
        default_factory=lambda: {
            "left_track": 0.0,
            "right_track": 0.0,
            "conveyor": 0.0,
            "elevator": 0.0,
            "actuator": 0.0,
        }
    )
    _prev_act_pos: float | None = None

    def reset(self):
        for key in self._timers:
            self._timers[key] = 0.0
        self._prev_act_pos = None

    def step(self, dt, snap):
        """Advance mismatch debounce timers when armed and encoders are present."""
        if snap.get("state") != "ARMED" or not snap.get("has_encoders", True):
            self.reset()
            return
        if dt <= 0:
            return
        targets = snap["target"]
        rpms = snap["rpm"]
        act_cmd = float(snap.get("actuator", 0.0))
        act_pos = float(snap.get("actuator_pos", 0.30))
        at_limit = (act_cmd > 0.0 and act_pos >= 0.995) or (act_cmd < 0.0 and act_pos <= 0.005)
        act_stalled = (
            abs(act_cmd) >= 0.20
            and not at_limit
            and self._prev_act_pos is not None
            and abs(act_pos - self._prev_act_pos) < 1e-4
        )
        self._prev_act_pos = act_pos
        checks = (
            ("left_track", abs(targets[0]) >= 10.0 and abs(rpms[0]) < 2.0),
            ("right_track", abs(targets[1]) >= 10.0 and abs(rpms[1]) < 2.0),
            ("conveyor", bool(snap["conveyor"]) and abs(snap["conveyor_rpm"]) < 2.0),
            ("elevator", bool(snap["elevator"]) and abs(snap["elevator_rpm"]) < 2.0),
            ("actuator", act_stalled),
        )
        for part, stalled in checks:
            self._timers[part] = (self._timers[part] + dt) if stalled else 0.0

    def evaluate(self, snap):
        """Return list of active diagnostic entries {part, severity, summary}."""
        issues = []
        state = snap.get("state", "DISARMED")
        reason = snap.get("reason", "")
        esp32 = snap.get("esp32", "not configured")
        targets = snap["target"]
        rpms = snap["rpm"]
        currents = snap["currents"]
        battery_v = snap["battery_v"]
        temp_c = snap["temp_c"]
        fault_mask = snap.get("fault_mask", 0)

        def add(part, severity, summary):
            issues.append({"part": part, "severity": severity, "summary": summary})

        if esp32 == "offline":
            add(
                "esp32",
                "fault",
                "ESP32 controller offline — check USB cable, /dev/serial/by-id path, and board power.",
            )

        if snap.get("mode") == "esp32" and esp32 == "online" and not snap.get("status_fresh", True):
            add("esp32", "fault", "Controller status missing or stale. Motion locked.")

        if state == "ESTOP":
            if fault_mask & FAULT_HARDWARE_ESTOP:
                add(
                    "esp32",
                    "fault",
                    "Hardware emergency stop active on ESP32 — clear physical E-stop before resetting.",
                )
            elif snap.get("esp_estop_latched"):
                add("esp32", "fault", "Controller emergency stop latched. Reset requires confirmation.")
            else:
                add(
                    "operator_link",
                    "fault",
                    "Operator emergency stop latched — verify area is clear, then reset and re-arm.",
                )
        elif state == "FAULT" and esp32 != "offline" and "ESP32" not in reason:
            if "watchdog" in reason or "link" in reason or "command" in reason:
                add(
                    "operator_link",
                    "fault",
                    f"Control link fault ({reason}) — verify laptop-to-Jetson SSH/TCP connection.",
                )

        if fault_mask & FAULT_LEFT_DRIVER:
            add(
                "left_track",
                "fault",
                "Left Cytron driver fault pin active — check left motor driver wiring, fuse, and stall.",
            )
        if fault_mask & FAULT_RIGHT_DRIVER:
            add(
                "right_track",
                "fault",
                "Right Cytron driver fault pin active — check right motor driver wiring, fuse, and stall.",
            )
        if fault_mask & FAULT_CONVEYOR_DRIVER:
            add(
                "conveyor",
                "fault",
                "Conveyor driver fault pin active — check belt obstruction, driver power, and motor.",
            )
        if fault_mask & FAULT_ELEVATOR_DRIVER:
            add(
                "elevator",
                "fault",
                "Elevator driver fault pin active — check bucket jam, driver power, and motor.",
            )
        if fault_mask & FAULT_ACTUATOR_DRIVER:
            add(
                "actuator",
                "fault",
                "Linear actuator driver fault active — check actuator wiring, end-limit stop, or jam.",
            )
        if fault_mask & FAULT_ESP32_WATCHDOG:
            add(
                "esp32",
                "fault",
                "ESP32 internal serial watchdog tripped — check USB latency and serial baud stability.",
            )
        if fault_mask & FAULT_POWER_RAIL and snap.get("battery_state") != "INVALID":
            add(
                "power",
                "fault",
                f"Battery cutoff or power rail fault. Cutoff is {BATTERY_CUTOFF_V:.1f} V.",
            )

        batt_state = snap.get("battery_state", "OK")
        esp_err = snap.get("esp32_error", "")
        if esp_err and esp_err != "BATTERY_CUTOFF":
            add("esp32", "fault", f"ESP32 reported {esp_err}.")

        if self._timers["left_track"] >= self.stall_delay:
            add(
                "left_track",
                "fault",
                f"Left track stalled (target {targets[0]:.0f} RPM, measured {rpms[0]:.1f} RPM) — check motor, Cytron channel, or encoder.",
            )
        if self._timers["right_track"] >= self.stall_delay:
            add(
                "right_track",
                "fault",
                f"Right track stalled (target {targets[1]:.0f} RPM, measured {rpms[1]:.1f} RPM) — check motor, Cytron channel, or encoder.",
            )
        if self._timers["conveyor"] >= self.stall_delay:
            add(
                "conveyor",
                "fault",
                f"Conveyor not moving (demanded ON, measured {snap['conveyor_rpm']:.1f} RPM) — check belt jam or sensor.",
            )
        if self._timers["elevator"] >= self.stall_delay:
            add(
                "elevator",
                "fault",
                f"Elevator not moving (demanded ON, measured {snap['elevator_rpm']:.1f} RPM) — check bucket jam or sensor.",
            )
        if self._timers["actuator"] >= self.stall_delay:
            add(
                "actuator",
                "fault",
                "Linear actuator jammed mid-stroke — check T-slot rollers, clevis, or Cytron channel.",
            )

        channel_names = (
            ("left_track", "Left track motor"),
            ("right_track", "Right track motor"),
            ("conveyor", "Conveyor motor"),
            ("elevator", "Elevator motor"),
            ("actuator", "Linear actuator"),
        )
        for (part, label), amps in zip(channel_names, currents):
            if amps >= 28.0:
                add(part, "fault", f"{label} overcurrent ({amps:.1f} A) — mechanical jam or short.")
            elif amps >= 20.0:
                add(part, "warning", f"{label} high load ({amps:.1f} A) — inspect resistance.")

        if batt_state == "INVALID" or battery_v <= 0:
            add("power", "fault", "Battery reading invalid. Motion locked.")
        elif fault_mask & FAULT_POWER_RAIL:
            pass  # Already reported above, including cutoff hysteresis.
        elif battery_v <= BATTERY_CUTOFF_V or batt_state == "CUTOFF":
            add("power", "fault", f"Battery critically low ({battery_v:.1f} V).")
        elif battery_v <= BATTERY_WARNING_V or batt_state == "LOW":
            add("power", "warning", f"Battery low ({battery_v:.1f} V) — recharge soon.")

        if temp_c >= 80.0:
            add("power", "fault", f"Driver enclosure overtemperature ({temp_c:.1f} °C) — stop and cool.")
        elif temp_c >= 65.0:
            add("power", "warning", f"Driver enclosure warm ({temp_c:.1f} °C) — monitor cooling.")

        order = {"fault": 0, "warning": 1}
        issues.sort(key=lambda item: order.get(item["severity"], 2))
        return issues
