"""Physical ESP32 plant backend supporting Caterpillar_robot S3 protocol and TLM frames."""

from dataclasses import dataclass
import math
import time

from server.diagnostics import BATTERY_CUTOFF_V, FAULT_ESP32_WATCHDOG, FAULT_POWER_RAIL

STATUS_TIMEOUT = 0.35
RESET_TIMEOUT = 1.0


@dataclass
class Esp32Plant:
    """Translates operator demands to ESP32 commands and odometry/telemetry."""

    max_track_rpm: float = 80.0
    max_mech_rpm: float = 60.0
    wheel_separation_units: float = 1.0
    protocol: str = "tlm"
    has_encoders: bool = True
    conveyor_speed_pct: int = 100
    elevator_speed_pct: int = 100
    actuator_speed_pct: int = 100
    drive_test: bool = False

    target: tuple[float, float] = (0.0, 0.0)
    cmd_pair: tuple[float, float] = (0.0, 0.0)
    conveyor_cmd: bool = False
    elevator_cmd: bool = False
    conveyor_scale: float = 0.0
    elevator_scale: float = 0.0
    actuator_cmd: float = 0.0
    actuator_pct_applied: int = 0
    actuator_pos: float = 0.30
    actuator_max_mm: float = 100.0
    actuator_stroke_s: float = 2.0
    actuator_from_tlm: bool = False
    actuator_pct_from_tlm: bool = False

    rpm: tuple[float, float] = (0.0, 0.0)
    conveyor_rpm: float = 0.0
    elevator_rpm: float = 0.0
    battery_v: float = 0.0
    battery_state: str = "OK"
    currents: tuple[float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0)
    temp_c: float = 0.0
    fault_mask: int = 0
    esp32_error: str = ""
    esp_estop_latched: bool = False

    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0
    last_tlm_at: float = 0.0
    stop_pending: bool = True
    reset_pending: bool = False
    reset_sent: bool = False
    reset_ack: bool = False
    reset_confirmed: bool = False
    reset_deadline: float = 0.0
    esp_estop_reported: bool = False

    def status_fresh(self):
        return self.last_tlm_at > 0 and time.monotonic() - self.last_tlm_at < STATUS_TIMEOUT

    def cancel_reset(self):
        self.reset_pending = self.reset_sent = self.reset_ack = self.reset_confirmed = False
        self.reset_deadline = 0.0

    def invalidate_link(self):
        self.stop()
        self.cancel_reset()
        self.last_tlm_at = 0.0
        self.esp_estop_reported = False

    def stop(self):
        self.target = (0.0, 0.0)
        self.cmd_pair = (0.0, 0.0)
        self.conveyor_cmd = False
        self.elevator_cmd = False
        self.conveyor_scale = 0.0
        self.elevator_scale = 0.0
        self.actuator_cmd = 0.0
        self.stop_pending = True

    def request_reset(self, now):
        if self.reset_pending:
            raise ValueError("reset already requested")
        self.stop()
        self.reset_pending = True
        self.reset_deadline = now + RESET_TIMEOUT

    def drive(self, forward, turn, conveyor, elevator, conveyor_speed=1.0, elevator_speed=1.0, actuator=0.0):
        if self.drive_test and (conveyor or elevator or actuator or
                                abs(forward) + abs(turn) > .10 or (forward and turn)):
            self.stop()
            raise ValueError("Drive test requires one axis at 10% or less")
        pair = (forward + turn, forward - turn)
        scale = max(1.0, *(abs(v) for v in pair))
        norm = tuple(v / scale for v in pair)
        self.cmd_pair = norm
        self.target = tuple(self.max_track_rpm * v for v in norm)
        conv_s = max(-1.0, min(1.0, float(conveyor_speed))) if conveyor else 0.0
        elev_s = max(-1.0, min(1.0, float(elevator_speed))) if elevator else 0.0
        self.conveyor_cmd = bool(conveyor) and abs(conv_s) > 0.0
        self.elevator_cmd = bool(elevator) and abs(elev_s) > 0.0
        self.conveyor_scale = conv_s if self.conveyor_cmd else 0.0
        self.elevator_scale = elev_s if self.elevator_cmd else 0.0
        self.actuator_cmd = max(-1.0, min(1.0, float(actuator)))
        self.stop_pending = False

    def command_tuple(self):
        """Return signed [-1000, 1000] track/actuator commands and 0/1 mechanism flags (TLM mode)."""
        if self.stop_pending:
            return (0, 0, 0, 0, 0, True)
        left_i = max(-1000, min(1000, round(self.cmd_pair[0] * 1000)))
        right_i = max(-1000, min(1000, round(self.cmd_pair[1] * 1000)))
        act_i = max(-1000, min(1000, round(self.actuator_cmd * self.actuator_speed_pct / 100.0 * 1000)))
        return (left_i, right_i, int(self.conveyor_cmd), int(self.elevator_cmd), act_i, False)

    def caterpillar_percentages(self):
        """Return signed [-100, 100] percentages matching Caterpillar_robot ESP32-S3."""
        if self.stop_pending:
            return (0, 0, 0, 0, True)
        left_pct = max(-100, min(100, round(self.cmd_pair[0] * 100)))
        right_pct = max(-100, min(100, round(self.cmd_pair[1] * 100)))
        conv_pct = round(self.conveyor_speed_pct * self.conveyor_scale) if self.conveyor_cmd else 0
        elev_pct = round(self.elevator_speed_pct * self.elevator_scale) if self.elevator_cmd else 0
        return (left_pct, right_pct, conv_pct, elev_pct, False)

    def actuator_percentage(self):
        if self.stop_pending:
            return 0
        return round(self.actuator_speed_pct * self.actuator_cmd)

    def apply_telemetry(self, tlm):
        self.rpm = (tlm["left_rpm"], tlm["right_rpm"])
        self.conveyor_rpm = tlm["conveyor_rpm"]
        self.elevator_rpm = tlm["elevator_rpm"]
        self.battery_v = tlm["battery_v"]
        self.currents = (
            tlm["left_a"],
            tlm["right_a"],
            tlm["conveyor_a"],
            tlm["elevator_a"],
            tlm.get("actuator_a", 0.0),
        )
        if "actuator_pos" in tlm:
            self.actuator_pos = max(0.0, min(1.0, float(tlm["actuator_pos"])))
            self.actuator_from_tlm = True
        if "actuator_pct" in tlm:
            self.actuator_pct_applied = max(-100, min(100, int(tlm["actuator_pct"])))
            self.actuator_pct_from_tlm = True
        self.temp_c = tlm["temp_c"]
        self.fault_mask = tlm["fault_mask"]
        self.last_tlm_at = time.monotonic()

    def apply_caterpillar_line(self, line):
        """Parse ESP32_READY / BATT / STAT / ACK / ERR lines from Caterpillar_robot firmware."""
        text = line.strip()
        if not text:
            return False
        if text == "ESP32_READY":
            self.invalidate_link()
            return True
        if text.startswith("BATT,"):
            parts = text.split(",")
            if parts == ["BATT", "INVALID"]:
                volts, state = 0.0, "INVALID"
            elif len(parts) == 3 and parts[2] in ("OK", "LOW", "CUTOFF", "INVALID"):
                try:
                    volts = float(parts[1])
                except ValueError:
                    return False
                if not math.isfinite(volts):
                    return False
                state = parts[2]
            else:
                return False
            # A standalone battery message can inhibit motion. Only full status can clear it.
            self.battery_v, self.battery_state = volts, state
            if state in ("INVALID", "CUTOFF") or volts <= BATTERY_CUTOFF_V:
                self.fault_mask |= FAULT_POWER_RAIL
                self.stop()
            return True
        if self.drive_test:
            if text.startswith("STAT,"):
                return False
            if text.startswith("TEST10,STAT,"):
                text = text[7:]
        if text.startswith("STAT,"):
            parts = text.split(",")
            if len(parts) not in (9, 11):
                return False
            try:
                l_pct = int(parts[1])
                r_pct = int(parts[2])
                c_pct = int(parts[3])
                e_pct = int(parts[4])
                volts = float(parts[5])
                b_state = parts[6]
                estop_flag = int(parts[7])
                wdog_flag = int(parts[8])
                act_pct = int(parts[9]) if len(parts) == 11 else None
                act_pos = float(parts[10]) if len(parts) == 11 else None
            except ValueError:
                return False
            if (
                any(abs(v) > 100 for v in (l_pct, r_pct, c_pct, e_pct, act_pct or 0))
                or estop_flag not in (0, 1) or wdog_flag not in (0, 1)
                or not math.isfinite(volts)
                or b_state not in ("OK", "LOW", "CUTOFF", "INVALID")
                or (act_pos is not None and not 0 <= act_pos <= 1)
            ):
                return False
            if act_pct is None and self.actuator_pct_from_tlm:
                # A truncated frame cannot prove that a previously reported actuator stopped.
                return False
            if not self.has_encoders:
                self.rpm = (
                    l_pct * self.max_track_rpm / 100.0,
                    r_pct * self.max_track_rpm / 100.0,
                )
                self.conveyor_rpm = c_pct * self.max_mech_rpm / 100.0
                self.elevator_rpm = e_pct * self.max_mech_rpm / 100.0
            if act_pct is not None:
                self.actuator_pct_applied = max(-100, min(100, act_pct))
                self.actuator_pos = max(0.0, min(1.0, act_pos))
                self.actuator_from_tlm = True
                self.actuator_pct_from_tlm = True
            self.battery_v = volts
            self.battery_state = b_state
            stationary = not any((l_pct, r_pct, c_pct, e_pct, act_pct))
            self.esp_estop_reported = bool(estop_flag) and stationary
            self.esp_estop_latched |= bool(estop_flag)
            mask = self.fault_mask & ~(FAULT_POWER_RAIL | FAULT_ESP32_WATCHDOG)
            if b_state in ("CUTOFF", "INVALID") or volts <= BATTERY_CUTOFF_V:
                mask |= FAULT_POWER_RAIL
            if wdog_flag:
                mask |= FAULT_ESP32_WATCHDOG
            self.fault_mask = mask
            self.last_tlm_at = time.monotonic()
            if self.esp_estop_latched or mask:
                self.stop()
            if self.reset_ack:
                # Require a full, stationary report after the matching reset acknowledgement.
                if mask or estop_flag or not stationary:
                    self.cancel_reset()
                else:
                    self.esp_estop_latched = False
                    self.esp32_error = ""
                    self.reset_confirmed = True
            return True
        if text.startswith("ACK,"):
            if text == "ACK,E,OK":
                self.esp_estop_latched = True
                self.stop()
            elif text == "ACK,R,OK" and self.reset_sent:
                self.reset_ack = True
            return True
        if text.startswith("ERR,"):
            code = text.split(",", 1)[1]
            self.stop()
            self.cancel_reset()
            self.esp32_error = code or "PROTOCOL"
            if code in ("BATTERY_CUTOFF", "BATTERY_INVALID"):
                self.battery_state = "CUTOFF" if code == "BATTERY_CUTOFF" else "INVALID"
                self.fault_mask |= FAULT_POWER_RAIL
            elif code == "ESTOP_LATCHED":
                self.esp_estop_latched = True
            elif code == "WATCHDOG":
                self.fault_mask |= FAULT_ESP32_WATCHDOG
            return True
        return False

    def step(self, dt):
        if dt <= 0:
            return
        left_rpm, right_rpm = self.rpm
        scale = max(self.max_track_rpm, 1e-3)
        self.heading += (left_rpm - right_rpm) * dt / (scale * self.wheel_separation_units)
        distance = (left_rpm + right_rpm) * dt / (2.0 * scale)
        self.x += distance * math.sin(self.heading)
        self.y += distance * math.cos(self.heading)
        if not self.actuator_from_tlm:
            act_frac = 0.0 if self.stop_pending else self.actuator_cmd * self.actuator_speed_pct / 100.0
            self.actuator_pos = max(0.0, min(1.0, self.actuator_pos + act_frac * dt / self.actuator_stroke_s))

    def snapshot(self):
        act_out = (
            self.actuator_pct_applied / 100.0
            if self.actuator_pct_from_tlm
            else (0.0 if self.stop_pending else self.actuator_cmd)
        )
        return dict(
            target=self.target,
            rpm=self.rpm,
            pose=(self.x, self.y, self.heading),
            conveyor=self.conveyor_cmd,
            elevator=self.elevator_cmd,
            conveyor_rpm=self.conveyor_rpm,
            elevator_rpm=self.elevator_rpm,
            actuator=round(act_out, 4),
            actuator_pos=round(self.actuator_pos, 4),
            actuator_mm=round(self.actuator_pos * self.actuator_max_mm, 1),
            actuator_max_mm=round(self.actuator_max_mm, 1),
            battery_v=self.battery_v,
            battery_state=self.battery_state,
            currents=self.currents,
            temp_c=self.temp_c,
            fault_mask=self.fault_mask,
            has_encoders=self.has_encoders,
            drive_test=self.drive_test,
            esp32_error=self.esp32_error,
            esp_estop_latched=self.esp_estop_latched,
            esp_estop_reported=self.esp_estop_reported and self.status_fresh(),
            reset_pending=self.reset_pending,
            status_fresh=self.status_fresh(),
        )
