#pragma once
#include <stdint.h>

// ============================================================================
// ESP32-S3 Caterpillar Controller Pinout & Orientation Configuration
// Candidate electronics from jpranav733-wq/Caterpillar_robot (Cytron PWM+DIR drivers,
// 20 kHz 10-bit PWM, 11x battery divider on GPIO3, active-high buzzer GPIO21),
// unverified until the actual wiring, end limits and independent stop are checked.
// ============================================================================

// This is an unverified reference profile. Both shipped builds are serial probes only.
#ifndef ROVER_VERIFIED_OUTPUTS
#define ROVER_VERIFIED_OUTPUTS 0
#endif

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t SERIAL_WATCHDOG_MS = 650;
constexpr uint32_t CONTROL_LOOP_MS = 10;
constexpr uint32_t TELEMETRY_INTERVAL_MS = 1000;
constexpr uint32_t STATUS_INTERVAL_MS = 50;

// Motor Driver 1 (MD1 - Track encoder motors):
//   CH1 (Left track):  AN1 = PWM GPIO 10, IN1 = DIR GPIO 4
//   CH2 (Right track): AN2 = PWM GPIO 11, IN2 = DIR GPIO 5
constexpr uint8_t DRIVE_CHANNELS = 2;
constexpr uint8_t PWM_PINS[DRIVE_CHANNELS] = {10, 11};
constexpr uint8_t DIR_PINS[DRIVE_CHANNELS] = {4, 5};

// Orientation for OUR rover (calibrated from bench test: S moved forward, A turned right, D turned left):
// Flip the corresponding boolean here if a motor's physical leads are swapped.
constexpr bool INVERT_DRIVE[DRIVE_CHANNELS] = {true, false};

// Motor Driver 2 (MD2):
//   CH1 (100 mm Linear Actuator):                    AN1 = PWM GPIO 12, IN1 = DIR GPIO 6
//   CH2 (Conveyor + Bucket Elevator wired together): AN2 = PWM GPIO 13, IN2 = DIR GPIO 7
// (+pct on actuator = Extend / Raise elevator, -pct = Retract / Lower into pickup sand).
constexpr uint8_t CONVEYOR_PWM_PIN = 13;
constexpr uint8_t CONVEYOR_DIR_PIN = 7;
constexpr bool INVERT_CONVEYOR = false;
constexpr bool SHARED_MATERIAL_CHANNEL = true;

constexpr uint8_t ACTUATOR_PWM_PIN = 12;
constexpr uint8_t ACTUATOR_DIR_PIN = 6;
constexpr bool INVERT_ACTUATOR = false;
constexpr uint16_t ACTUATOR_MAX_MM = 100;
constexpr uint32_t ACTUATOR_STROKE_MS = 2000;

// Timed pulse defaults (used when standalone single-letter C / Z / X commands are sent)
constexpr int16_t CONVEYOR_PULSE_PCT = 100;
constexpr int16_t ELEVATOR_PULSE_PCT = 50;
constexpr uint32_t CONVEYOR_PULSE_MS = 10000;
constexpr uint32_t ELEVATOR_PULSE_MS = 2000;

// PWM & smooth ramping (RAMP_STEP=3 every 10 ms => ~333 ms 0->100%)
constexpr uint32_t PWM_HZ = 20000;
constexpr uint8_t PWM_BITS = 10;
constexpr int PWM_MAX = (1 << PWM_BITS) - 1;
constexpr int16_t RAMP_STEP = 3;

// Battery voltage divider (100k / 10k -> 11.0x) on GPIO 3 & buzzer on GPIO 21
constexpr uint8_t ADC_PIN = 3;
constexpr uint8_t BUZZER_PIN = 21;
constexpr float DIVIDER_RATIO = 11.0f;
constexpr float ADC_CAL = 1.000f;

constexpr float WARNING_V = 22.2f;
constexpr float WARNING_RECOVER_V = 22.6f;
constexpr float CUTOFF_V = 21.4f;
constexpr float CUTOFF_RECOVER_V = 21.6f;
constexpr uint32_t BATTERY_MS = 250;
constexpr uint8_t ADC_SAMPLES = 16;

constexpr bool BUZZER_ACTIVE_HIGH = true;
constexpr uint32_t WARN_ON_MS = 180;
constexpr uint32_t WARN_OFF_MS = 820;
constexpr uint32_t CUTOFF_ON_MS = 500;
constexpr uint32_t CUTOFF_OFF_MS = 500;
