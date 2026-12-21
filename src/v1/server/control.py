"""Single-owner state machine. Only a fresh valid drive renews the motion lease."""
import json
import logging
import math
from pathlib import Path
from server.diagnostics import (
    BATTERY_CUTOFF_V, Diagnostics, FAULT_ESP32_WATCHDOG, FAULT_HARDWARE_ESTOP,
)
from server.simulation.hardware import Rover


def config(path):
    data = decode(Path(path).read_text())
    if type(data) is not dict or type(data.get('port')) is not int or not 1 <= data['port'] <= 65535:
        raise ValueError('Expected valid TCP port in configuration')
    mode = data.get('mode')
    serial = data.get('serial_device')
    if serial is not None and (type(serial) is not str or not serial.startswith('/dev/')):
        raise ValueError('Expected optional /dev/ serial device path')
    if mode == 'simulation':
        if set(data) != {'mode', 'port', 'serial_device'}:
            raise ValueError('Expected simulation mode, TCP port and optional /dev/ serial device')
        return data
    if mode == 'esp32':
        if set(data) != {'mode', 'port', 'serial_device', 'hardware'} or not serial:
            raise ValueError('ESP32 mode requires serial_device and verified hardware section')
        hw = data.get('hardware')
        if type(hw) is not dict or hw.get('verified') is not True:
            raise ValueError('Hardware configuration must be verified before enabling ESP32 mode')
        for key in ('max_track_rpm', 'max_mech_rpm', 'wheel_separation_units'):
            val = hw.get(key)
            if type(val) not in (int, float) or not math.isfinite(val) or val <= 0:
                raise ValueError(f'Invalid positive numeric hardware.{key}')
        proto = hw.get('protocol', 'caterpillar')
        if proto not in ('caterpillar', 'tlm'):
            raise ValueError('Invalid hardware.protocol')
        if type(hw.get('drive_test', False)) is not bool or (hw.get('drive_test') and proto != 'caterpillar'):
            raise ValueError('Invalid drive test profile')
        if 'has_encoders' in hw and type(hw['has_encoders']) is not bool:
            raise ValueError('Invalid hardware.has_encoders')
        for pct_key in ('conveyor_speed_pct', 'elevator_speed_pct', 'actuator_speed_pct'):
            if pct_key in hw:
                pct = hw[pct_key]
                if type(pct) is not int or not 1 <= pct <= 100:
                    raise ValueError(f'Invalid hardware.{pct_key}')
        return data
    raise ValueError('Expected simulation or esp32 mode')


def decode(line):
    def unique(pairs):
        obj = dict(pairs)
        if len(obj) != len(pairs):
            raise ValueError('duplicate field')
        return obj
    obj = json.loads(line, object_pairs_hook=unique)
    if not isinstance(obj, dict):
        raise ValueError('expected JSON object')
    return obj


class Control:
    lease = .65

    def __init__(self, plant=None, mode='simulation'):
        self.rover = plant if plant is not None else Rover()
        self.mode = mode
        self.state = 'DISARMED'
        self.reason = 'startup'
        self.deadline = 0
        self.serial = 'not configured'
        self.diagnostics = Diagnostics()
        self.latched_issue = None

    def halt(self, state, reason):
        self.rover.stop()
        self.diagnostics.reset()
        if state in ('DISARMED', 'ARMED'):
            self.latched_issue = None
        self.state, self.reason = state, reason
        logging.log(logging.WARNING if state in ('FAULT', 'ESTOP') else logging.INFO,
                    '%s | %s', state, reason)

    def lost(self, reason):
        if getattr(self.rover, 'reset_pending', False):
            self.rover.cancel_reset()
            self.reason = 'reset cancelled on link loss'
        if self.state == 'ARMED':
            self.halt('FAULT', reason)

    def _raw_snapshot(self):
        return dict(mode=self.mode, state=self.state, reason=self.reason,
                    esp32=self.serial, **self.rover.snapshot())

    def tick(self, now, dt):
        raw = self._raw_snapshot()
        hard_stop = raw.get('fault_mask', 0) & FAULT_HARDWARE_ESTOP
        if hard_stop or (raw.get('esp_estop_latched') and self.state != 'ESTOP'):
            if hasattr(self.rover, 'cancel_reset'):
                self.rover.cancel_reset()
            if self.state != 'ESTOP':
                self.halt('ESTOP', 'hardware emergency stop' if hard_stop else 'controller emergency stop')
            return
        if raw.get('reset_pending'):
            if now >= self.rover.reset_deadline or self.serial != 'online' or not raw['status_fresh']:
                self.rover.cancel_reset()
                self.reason = 'controller reset unconfirmed'
            elif self.rover.reset_confirmed:
                self.rover.cancel_reset()
                self.halt('DISARMED', 'controller reset confirmed')
            return
        if (self.mode == 'esp32' and self.state == 'DISARMED'
                and self.serial == 'online' and raw.get('status_fresh')):
            for issue in self.diagnostics.evaluate(raw):
                if issue['severity'] == 'fault':
                    self.halt('FAULT', issue['summary'])
                    self.latched_issue = issue
                    return
        if self.state == 'ARMED':
            if now >= self.deadline:
                self.lost('drive watchdog expired')
            else:
                step_dt = min(dt, .1)
                self.rover.step(step_dt)
                raw = self._raw_snapshot()
                if raw.get('fault_mask', 0) & FAULT_HARDWARE_ESTOP:
                    self.halt('ESTOP', 'hardware emergency stop')
                    return
                self.diagnostics.step(step_dt, raw)
                for issue in self.diagnostics.evaluate(raw):
                    if issue['severity'] == 'fault':
                        self.lost(issue['summary'])
                        self.latched_issue = issue
                        break

    def interlock(self, raw):
        """Use the same inhibit reason in the command path and operator display."""
        if self.mode != 'esp32':
            return ''
        if self.serial != 'online' or not raw.get('status_fresh'):
            return 'Controller status unavailable. Stop unconfirmed.'
        if raw['fault_mask'] & FAULT_HARDWARE_ESTOP:
            return 'Physical emergency stop active.'
        if raw['reset_pending']:
            return 'Waiting for reset acknowledgement and zero output.'
        if raw['battery_v'] <= BATTERY_CUTOFF_V or raw['battery_state'] in ('CUTOFF', 'INVALID'):
            return 'Battery reading unsafe. Motion locked.'
        can_reset = self.rover.protocol == 'caterpillar'
        if raw['fault_mask'] & ~(FAULT_ESP32_WATCHDOG if can_reset else 0):
            return 'Clear the controller fault before resetting.'
        if self.state == 'ESTOP' and can_reset and not raw['esp_estop_reported']:
            return 'Waiting for controller emergency stop confirmation.'
        return ''

    def apply(self, msg, now):
        self.tick(now, 0)
        op = msg.get('op')
        fields = {'id', 'op'}
        optional = set()
        if op == 'drive':
            fields.update(('forward', 'turn', 'conveyor', 'elevator'))
            optional.update(('conveyor_speed', 'elevator_speed', 'actuator'))
        keys = set(msg)
        if not (fields <= keys <= (fields | optional)):
            raise ValueError('unexpected or missing fields')
        if op == 'estop':
            if hasattr(self.rover, 'cancel_reset'):
                self.rover.cancel_reset()
            self.halt('ESTOP', 'operator emergency stop')
        elif op == 'reset' and self.state in ('ESTOP', 'FAULT'):
            raw = self._raw_snapshot()
            if self.mode == 'esp32':
                reason = self.interlock(raw)
                if reason:
                    raise ValueError(reason)
                if self.rover.protocol == 'caterpillar':
                    self.rover.request_reset(now)
                    self.reason = 'waiting for controller reset'
                    return
            self.halt('DISARMED', 'operator reset')
        elif op == 'disarm' and self.state == 'ARMED':
            self.halt('DISARMED', 'operator disarmed')
        elif op == 'arm' and self.state == 'DISARMED' and self.serial != 'offline':
            reason = self.interlock(self._raw_snapshot())
            if reason:
                raise ValueError(reason)
            self.halt('ARMED', 'operator armed')
            self.deadline = now + self.lease
        elif op == 'drive' and self.state == 'ARMED':
            for key in ('forward', 'turn'):
                v = msg[key]
                if type(v) not in (int, float) or not -1 <= v <= 1 or not math.isfinite(v):
                    raise ValueError('invalid axis')
            if any(type(msg[k]) is not bool for k in ('conveyor', 'elevator')):
                raise ValueError('invalid mechanism command')
            mech_speeds = []
            for key in ('conveyor_speed', 'elevator_speed'):
                v = msg.get(key, 1.0)
                if type(v) not in (int, float) or not -1 <= v <= 1 or not math.isfinite(v):
                    raise ValueError('invalid mechanism speed')
                mech_speeds.append(float(v))
            act = msg.get('actuator', 0.0)
            if type(act) not in (int, float) or not -1 <= act <= 1 or not math.isfinite(act):
                raise ValueError('invalid actuator demand')
            self.rover.drive(
                msg['forward'], msg['turn'], msg['conveyor'], msg['elevator'],
                *mech_speeds, actuator=float(act),
            )
            self.deadline = now + self.lease
        elif op != 'status':
            raise ValueError('unknown operation or invalid state')

    def snapshot(self):
        raw = self._raw_snapshot()
        issues = self.diagnostics.evaluate(raw)
        if self.state in ('FAULT', 'ESTOP') and self.latched_issue is not None:
            if not any(
                i['part'] == self.latched_issue['part'] and i['summary'] == self.latched_issue['summary']
                for i in issues
            ):
                issues = [self.latched_issue, *issues]
        if self.mode == 'esp32':
            raw['interlock'] = self.interlock(raw)
        raw['diagnostics'] = issues
        return raw
