"""Normalized actuator ports. All speeds and dynamics here are synthetic."""
from dataclasses import dataclass, field
from typing import Protocol
import math


class Motor(Protocol):
    def write(self, demand: float) -> None: ...


class Encoder(Protocol):
    def rpm(self) -> float: ...


@dataclass
class Ports:
    left: Motor
    right: Motor
    conveyor: Motor
    elevator: Motor
    actuator: Motor
    left_encoder: Encoder
    right_encoder: Encoder


@dataclass
class VirtualMotor:
    demand: float = 0.0

    def write(self, demand):
        self.demand = max(-1.0, min(1.0, demand))


@dataclass
class VirtualTrack(VirtualMotor):
    speed: float = 0.0

    def rpm(self):
        return self.speed

    def step(self, dt):
        self.speed += (100 * self.demand - self.speed) * (1 - math.exp(-dt / .25))


@dataclass
class VirtualMechanism(VirtualMotor):
    speed: float = 0.0
    nominal_rpm: float = 60.0

    def rpm(self):
        return self.speed

    def step(self, dt):
        self.speed += (self.nominal_rpm * self.demand - self.speed) * (1 - math.exp(-dt / .15))


@dataclass
class VirtualLinearActuator(VirtualMotor):
    """Simulated 100 mm linear actuator sliding the elevator assembly across [0, 1] stroke."""

    speed: float = 0.0
    position: float = 0.30
    stroke_seconds: float = 2.0
    max_mm: float = 100.0

    def step(self, dt):
        target = self.demand
        if (target > 0.0 and self.position >= 1.0) or (target < 0.0 and self.position <= 0.0):
            target = 0.0
        self.speed += (target - self.speed) * (1 - math.exp(-dt / .08))
        if abs(self.speed) < 0.005 and target == 0.0:
            self.speed = 0.0
        self.position = max(0.0, min(1.0, self.position + self.speed * dt / self.stroke_seconds))


@dataclass
class PID:
    integral: float = 0.0
    previous: float = 0.0

    def update(self, target, measured, dt):
        error = target - measured
        self.integral = max(-50, min(50, self.integral + error * dt))
        derivative = (error - self.previous) / dt
        self.previous = error
        return target / 100 + .006 * error + .001 * self.integral + .0001 * derivative


@dataclass
class Rover:
    left: VirtualTrack = field(default_factory=VirtualTrack)
    right: VirtualTrack = field(default_factory=VirtualTrack)
    conveyor_drive: VirtualMechanism = field(default_factory=VirtualMechanism)
    elevator_drive: VirtualMechanism = field(default_factory=VirtualMechanism)
    actuator_drive: VirtualLinearActuator = field(default_factory=VirtualLinearActuator)
    x: float = 0
    y: float = 0
    heading: float = 0

    def __post_init__(self):
        self.ports = Ports(
            self.left, self.right, self.conveyor_drive, self.elevator_drive,
            self.actuator_drive, self.left, self.right,
        )
        self.stop()

    def stop(self):
        self.target = (0, 0)
        self.controllers = (PID(), PID())
        for motor in (
            self.ports.left, self.ports.right, self.ports.conveyor,
            self.ports.elevator, self.ports.actuator,
        ):
            motor.write(0)
        self.left.speed = self.right.speed = 0
        self.conveyor_drive.speed = self.elevator_drive.speed = self.actuator_drive.speed = 0

    def drive(self, forward, turn, conveyor, elevator, conveyor_speed=1.0, elevator_speed=1.0, actuator=0.0):
        pair = (forward + turn, forward - turn)
        scale = max(1, *(abs(x) for x in pair))
        self.target = tuple(80 * x / scale for x in pair)
        self.ports.conveyor.write(float(conveyor_speed) if conveyor else 0.0)
        self.ports.elevator.write(float(elevator_speed) if elevator else 0.0)
        self.ports.actuator.write(float(actuator))

    def step(self, dt):
        if dt <= 0:
            return
        channels = ((self.ports.left, self.ports.left_encoder),
                    (self.ports.right, self.ports.right_encoder))
        for target, pid, (motor, encoder) in zip(self.target, self.controllers, channels):
            motor.write(pid.update(target, encoder.rpm(), dt))
        self.left.step(dt)
        self.right.step(dt)
        self.conveyor_drive.step(dt)
        self.elevator_drive.step(dt)
        self.actuator_drive.step(dt)
        # Normalized map units, independent of chassis dimensions.
        self.heading += (self.left.speed - self.right.speed) * dt / 80
        distance = (self.left.speed + self.right.speed) * dt / 160
        self.x += distance * math.sin(self.heading)
        self.y += distance * math.cos(self.heading)

    def snapshot(self):
        left_rpm = self.ports.left_encoder.rpm()
        right_rpm = self.ports.right_encoder.rpm()
        conv_rpm = self.conveyor_drive.rpm()
        elev_rpm = self.elevator_drive.rpm()
        # Elevator load increases when lowered into sand digging depth (pos < 0.25).
        dig_load = 1.45 if self.actuator_drive.position < 0.25 else 1.0
        act_amps = (
            round(0.5 + 1.8 * abs(self.actuator_drive.speed), 2)
            if abs(self.actuator_drive.speed) > 0.05
            else 0.0
        )
        currents = (
            round(0.4 + 0.08 * abs(left_rpm), 2) if abs(left_rpm) > 0.2 else 0.0,
            round(0.4 + 0.08 * abs(right_rpm), 2) if abs(right_rpm) > 0.2 else 0.0,
            round(0.3 + 0.06 * abs(conv_rpm), 2) if abs(conv_rpm) > 0.2 else 0.0,
            round((0.3 + 0.07 * abs(elev_rpm)) * dig_load, 2) if abs(elev_rpm) > 0.2 else 0.0,
            act_amps,
        )
        return dict(
            target=self.target,
            rpm=(left_rpm, right_rpm),
            pose=(self.x, self.y, self.heading),
            conveyor=bool(self.ports.conveyor.demand),
            elevator=bool(self.ports.elevator.demand),
            conveyor_rpm=conv_rpm,
            elevator_rpm=elev_rpm,
            actuator=round(float(self.ports.actuator.demand), 4),
            actuator_pos=round(float(self.actuator_drive.position), 4),
            actuator_mm=round(float(self.actuator_drive.position * self.actuator_drive.max_mm), 1),
            actuator_max_mm=round(float(self.actuator_drive.max_mm), 1),
            battery_v=24.2,
            battery_state="OK",
            currents=currents,
            temp_c=34.0,
            fault_mask=0,
            has_encoders=True,
            esp32_error="",
        )
