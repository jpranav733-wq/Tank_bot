#define ROVER_VERIFIED_OUTPUTS 1
#define ROVER_DRIVE_TEST 0
// The default firmware only acknowledges nonce probes. It never initializes motor GPIO.
#include <Arduino.h>
#include "hardware_config.h"
#include "protocol.h"

#ifndef ROVER_DRIVE_TEST
#define ROVER_DRIVE_TEST 0
#endif

#if !ROVER_VERIFIED_OUTPUTS
namespace {
PingParser probe;
}

void setup() { Serial.begin(SERIAL_BAUD); }

void loop() {
    char nonce[9];
    for (int n = 0; n < 128 && Serial.available() > 0; ++n) {
        if (probe.feed(static_cast<char>(Serial.read()), nonce)) Serial.printf("ACK %s\n", nonce);
    }
}
#else
namespace {
CaterpillarParser parser;
#if ROVER_DRIVE_TEST
// Isolated tracks only. A held command cannot renew the pulse or change direction.
constexpr uint32_t TEST_PULSE_MS = 200;
constexpr uint32_t TEST_LINK_MS = 150;
constexpr int TEST_PERCENT = 10;
bool testReady = false, testRunning = false;
uint32_t testStarted = 0;
constexpr uint8_t activeChannels = 2;
#else
constexpr uint8_t activeChannels = DRIVE_CHANNELS;
#endif

int16_t target[DRIVE_CHANNELS] = {0};
int16_t applied[DRIVE_CHANNELS] = {0};

int16_t convTarget = 0;
int16_t convApplied = 0;
int16_t elevTarget = 0;
int16_t elevApplied = 0;
int16_t actTarget = 0;
int16_t actApplied = 0;
float actuatorPos = 0.30f;

bool conveyorTimed = false;
bool elevatorTimed = false;
bool elevatorTimedRev = false;
uint32_t conveyorPulseStart = 0;
uint32_t elevatorPulseStart = 0;

uint32_t lastDrive = 0;
uint32_t lastAux = 0;
uint32_t lastControl = 0;
uint32_t lastBattery = 0;
uint32_t lastTelemetry = 0;
uint32_t lastStatus = 0;

float batteryV = 0.0f;
bool batteryValid = false;
bool warning = false;
bool cutoff = false;
bool estop = false;
bool watchdogTripped = true;  // Boot and reconnect require a deliberate reset.

void pwmSetupPin(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)ch;
    if (!ledcAttach(pin, PWM_HZ, PWM_BITS)) {
        Serial.printf("FATAL: PWM init failed on GPIO %u\n", pin);
        while (true) delay(1000);
    }
    ledcWrite(pin, 0);
#else
    ledcSetup(ch, PWM_HZ, PWM_BITS);
    ledcAttachPin(pin, ch);
    ledcWrite(ch, 0);
#endif
}

void pwmWritePin(uint8_t pin, uint8_t ch, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)ch;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(ch, duty);
#endif
}

void buzzer(bool on) {
    if (ROVER_DRIVE_TEST) return;
    digitalWrite(BUZZER_PIN, (on == BUZZER_ACTIVE_HIGH) ? HIGH : LOW);
}

void applyChannel(uint8_t pwmPin, uint8_t dirPin, uint8_t ch, bool invert, int16_t pct) {
    if (ROVER_DRIVE_TEST && ch >= activeChannels) return;
    pct = constrain(pct, -100, 100);
    if (invert) pct = -pct;
    if (pct == 0) {
        pwmWritePin(pwmPin, ch, 0);
        digitalWrite(dirPin, LOW);
        return;
    }
    digitalWrite(dirPin, pct > 0 ? HIGH : LOW);
    pwmWritePin(pwmPin, ch, (abs(pct) * PWM_MAX) / 100);
}

void hardStopOutputs() {
#if ROVER_DRIVE_TEST
    testRunning = testReady = false;
#endif
    for (uint8_t i = 0; i < DRIVE_CHANNELS; ++i) {
        target[i] = 0;
        applied[i] = 0;
        applyChannel(PWM_PINS[i], DIR_PINS[i], i, INVERT_DRIVE[i], 0);
    }
    convTarget = convApplied = 0;
    elevTarget = elevApplied = 0;
    actTarget = actApplied = 0;
    conveyorTimed = false;
    elevatorTimed = false;
    elevatorTimedRev = false;
    applyChannel(CONVEYOR_PWM_PIN, CONVEYOR_DIR_PIN, 2, INVERT_CONVEYOR, 0);
    applyChannel(ACTUATOR_PWM_PIN, ACTUATOR_DIR_PIN, 3, INVERT_ACTUATOR, 0);
}

int16_t rampStep(int16_t cur, int16_t desired) {
    if (cur < desired) return min<int16_t>(cur + RAMP_STEP, desired);
    if (cur > desired) return max<int16_t>(cur - RAMP_STEP, desired);
    return cur;
}

void checkWatchdog(uint32_t now) {
#if ROVER_DRIVE_TEST
    if (testRunning && now - lastDrive >= TEST_LINK_MS) {
        watchdogTripped = true;
        hardStopOutputs();
    } else if (testRunning && now - testStarted >= TEST_PULSE_MS) {
        hardStopOutputs();
    }
#endif
    bool driveActive = false;
    for (uint8_t i = 0; i < DRIVE_CHANNELS; ++i) {
        driveActive |= target[i] != 0 || applied[i] != 0;
    }
    const bool auxActive = conveyorTimed || elevatorTimed || convTarget || convApplied ||
                           elevTarget || elevApplied || actTarget || actApplied;
    if ((driveActive && now - lastDrive >= SERIAL_WATCHDOG_MS) ||
        (auxActive && now - lastAux >= SERIAL_WATCHDOG_MS)) {
        watchdogTripped = true;
        hardStopOutputs();
    }
}

void updateControl() {
    uint32_t now = millis();
    checkWatchdog(now);
    if (now - lastControl < CONTROL_LOOP_MS) return;
    lastControl = now;

    if (conveyorTimed && (uint32_t)(now - conveyorPulseStart) >= CONVEYOR_PULSE_MS) {
        convTarget = 0;
        conveyorTimed = false;
        Serial.println("ACK,C,STOPPED");
    }
    if (elevatorTimed && (uint32_t)(now - elevatorPulseStart) >= ELEVATOR_PULSE_MS) {
        elevTarget = 0;
        elevatorTimed = false;
        Serial.println(elevatorTimedRev ? "ACK,X,STOPPED" : "ACK,Z,STOPPED");
        elevatorTimedRev = false;
    }

    if (estop || watchdogTripped || cutoff || !batteryValid) {
        hardStopOutputs();
        return;
    }
    for (uint8_t i = 0; i < DRIVE_CHANNELS; ++i) {
        applied[i] = rampStep(applied[i], target[i]);
        applyChannel(PWM_PINS[i], DIR_PINS[i], i, INVERT_DRIVE[i], applied[i]);
    }
    int16_t matTarget = convTarget;
    if (SHARED_MATERIAL_CHANNEL && abs(elevTarget) > abs(matTarget)) matTarget = elevTarget;
    convApplied = rampStep(convApplied, matTarget);
    elevApplied = SHARED_MATERIAL_CHANNEL ? convApplied : rampStep(elevApplied, elevTarget);
    actApplied = rampStep(actApplied, actTarget);
    if ((actApplied > 0 && actuatorPos >= 1.0f) || (actApplied < 0 && actuatorPos <= 0.0f)) {
        actApplied = 0;
    }
    applyChannel(CONVEYOR_PWM_PIN, CONVEYOR_DIR_PIN, 2, INVERT_CONVEYOR, convApplied);
    applyChannel(ACTUATOR_PWM_PIN, ACTUATOR_DIR_PIN, 3, INVERT_ACTUATOR, actApplied);
    actuatorPos = constrain(
        actuatorPos + (actApplied / 100.0f) * (CONTROL_LOOP_MS / static_cast<float>(ACTUATOR_STROKE_MS)),
        0.0f,
        1.0f
    );
}

void sampleBattery() {
    uint32_t now = millis();
    if (now - lastBattery < BATTERY_MS) return;
    lastBattery = now;

    uint32_t sum = 0;
    for (uint8_t i = 0; i < ADC_SAMPLES; ++i) {
        sum += static_cast<uint32_t>(analogReadMilliVolts(ADC_PIN));
        delayMicroseconds(120);
    }
    float adcV = (sum / static_cast<float>(ADC_SAMPLES)) / 1000.0f;
    batteryV = adcV * DIVIDER_RATIO * ADC_CAL;
    batteryValid = (adcV > 0.05f && batteryV < 35.0f);
    if (ROVER_DRIVE_TEST && batteryV > 25.2f) batteryValid = false;

    if (!batteryValid) {
        warning = false;
        cutoff = true;
        watchdogTripped = true;
        hardStopOutputs();
        return;
    }
    if (!warning && batteryV <= WARNING_V) warning = true;
    else if (warning && batteryV >= WARNING_RECOVER_V) warning = false;

    if (!cutoff && batteryV <= CUTOFF_V) {
        cutoff = true;
        watchdogTripped = true;
        hardStopOutputs();
    } else if (cutoff && batteryV >= CUTOFF_RECOVER_V) {
        cutoff = false;
    }
}

void updateBuzzer() {
    if (!batteryValid || (!warning && !cutoff)) {
        buzzer(false);
        return;
    }
    uint32_t on = cutoff ? CUTOFF_ON_MS : WARN_ON_MS;
    uint32_t off = cutoff ? CUTOFF_OFF_MS : WARN_OFF_MS;
    buzzer((millis() % (on + off)) < on);
}

const char* battLabel() {
    if (!batteryValid) return "INVALID";
    if (cutoff) return "CUTOFF";
    if (warning) return "LOW";
    return "OK";
}

void emitTelemetry() {
    uint32_t now = millis();
    if (now - lastTelemetry >= TELEMETRY_INTERVAL_MS) {
        lastTelemetry = now;
        if (!batteryValid) Serial.println("BATT,INVALID");
        else Serial.printf("BATT,%.2f,%s\n", batteryV, battLabel());
    }
    if (now - lastStatus >= STATUS_INTERVAL_MS) {
        lastStatus = now;
        Serial.printf(
#if ROVER_DRIVE_TEST
            "TEST10,"
#endif
            "STAT,%d,%d,%d,%d,%.2f,%s,%d,%d,%d,%.2f\n",
            applied[0],
            applied[1],
            convApplied,
            elevApplied,
            batteryValid ? batteryV : 0.0f,
            battLabel(),
            estop ? 1 : 0,
            watchdogTripped ? 1 : 0,
            actApplied,
            actuatorPos
        );
    }
}

void handleFrame(const CatFrame& frame) {
    uint32_t now = millis();
    // Check expiry before a late frame can renew either lease.
    checkWatchdog(now);
    const bool motion = frame.kind == CatKind::DRIVE || frame.kind == CatKind::AUX ||
                        frame.kind == CatKind::CONVEYOR_PULSE || frame.kind == CatKind::ELEVATOR_FWD_PULSE ||
                        frame.kind == CatKind::ELEVATOR_REV_PULSE;
    if (motion) {
        if (estop) { Serial.println("ERR,ESTOP_LATCHED"); return; }
        if (!batteryValid) { Serial.println("ERR,BATTERY_INVALID"); return; }
        if (cutoff) { Serial.println("ERR,BATTERY_CUTOFF"); return; }
        if (watchdogTripped) { Serial.println("ERR,WATCHDOG"); return; }
    }
#if ROVER_DRIVE_TEST
    if (motion && frame.kind != CatKind::DRIVE) {
        if (frame.kind != CatKind::AUX || frame.conveyor_pct || frame.elevator_pct || frame.actuator_pct) {
            watchdogTripped = true;
            hardStopOutputs();
            Serial.println("ERR,WATCHDOG");
        }
        return;
    }
#endif
    switch (frame.kind) {
        case CatKind::PING:
            Serial.printf("ACK %s\n", frame.nonce);
            break;
        case CatKind::HEARTBEAT:
            Serial.println("ACK,H,OK");
            break;
        case CatKind::STOP:
            hardStopOutputs();
            Serial.println("ACK,S,OK");
            break;
        case CatKind::ESTOP:
            estop = true;
            hardStopOutputs();
            Serial.println("ACK,E,OK");
            break;
        case CatKind::RESET_ESTOP:
            hardStopOutputs();
            if (!batteryValid) { Serial.println("ERR,BATTERY_INVALID"); return; }
            if (cutoff) { Serial.println("ERR,BATTERY_CUTOFF"); return; }
            estop = false;
            watchdogTripped = false;
            lastDrive = lastAux = now;
            Serial.println("ACK,R,OK");
            break;
        case CatKind::DRIVE:
            lastDrive = now;
#if ROVER_DRIVE_TEST
            if (frame.seq < 0 || frame.speeds[2] || frame.speeds[3] ||
                abs(frame.speeds[0]) != abs(frame.speeds[1]) || abs(frame.speeds[0]) > TEST_PERCENT) {
                watchdogTripped = true;
                hardStopOutputs();
                Serial.println("ERR,WATCHDOG");
                return;
            }
            if (!frame.speeds[0]) {
                hardStopOutputs();
                testReady = true;
            } else if (testReady) {
                testReady = false;
                testRunning = true;
                testStarted = now;
                target[0] = frame.speeds[0];
                target[1] = frame.speeds[1];
            } else if (testRunning && (frame.speeds[0] != target[0] || frame.speeds[1] != target[1])) {
                hardStopOutputs();
            }
#else
            for (uint8_t i = 0; i < DRIVE_CHANNELS; ++i) target[i] = frame.speeds[i];
#endif
            if (frame.seq >= 0) Serial.printf("ACK,M,OK,%ld\n", frame.seq);
            else Serial.println("ACK,M,OK");
            break;
        case CatKind::AUX:
            lastAux = now;
            conveyorTimed = false;
            elevatorTimed = false;
            convTarget = frame.conveyor_pct;
            elevTarget = frame.elevator_pct;
            actTarget = frame.has_actuator ? frame.actuator_pct : 0;
            Serial.println("ACK,A,OK");
            break;
        case CatKind::CONVEYOR_PULSE:
            if (conveyorTimed) { Serial.println("ACK,C,BUSY"); return; }
            convTarget = CONVEYOR_PULSE_PCT;
            lastAux = conveyorPulseStart = now;
            conveyorTimed = true;
            Serial.println("ACK,C,STARTED");
            break;
        case CatKind::ELEVATOR_FWD_PULSE:
            if (elevatorTimed) { Serial.println("ACK,Z,BUSY"); return; }
            elevTarget = ELEVATOR_PULSE_PCT;
            lastAux = elevatorPulseStart = now;
            elevatorTimed = true;
            elevatorTimedRev = false;
            Serial.println("ACK,Z,STARTED");
            break;
        case CatKind::ELEVATOR_REV_PULSE:
            if (elevatorTimed) { Serial.println("ACK,X,BUSY"); return; }
            elevTarget = -ELEVATOR_PULSE_PCT;
            lastAux = elevatorPulseStart = now;
            elevatorTimed = true;
            elevatorTimedRev = true;
            Serial.println("ACK,X,STARTED");
            break;
        case CatKind::ERROR:
            watchdogTripped = true;
            hardStopOutputs();
            Serial.printf("ERR,%s\n", frame.err_code ? frame.err_code : "PARSE");
            break;
        case CatKind::NONE:
            break;
    }
}
}  // namespace

void setup() {
    Serial.begin(SERIAL_BAUD);
    for (uint8_t i = 0; i < DRIVE_CHANNELS; ++i) {
        if (i >= activeChannels) break;
        pinMode(DIR_PINS[i], OUTPUT);
        digitalWrite(DIR_PINS[i], LOW);
        pwmSetupPin(PWM_PINS[i], i);
    }
#if !ROVER_DRIVE_TEST
    pinMode(CONVEYOR_DIR_PIN, OUTPUT);
    digitalWrite(CONVEYOR_DIR_PIN, LOW);
    pwmSetupPin(CONVEYOR_PWM_PIN, 2);

    pinMode(ACTUATOR_DIR_PIN, OUTPUT);
    digitalWrite(ACTUATOR_DIR_PIN, LOW);
    pwmSetupPin(ACTUATOR_PWM_PIN, 3);

    pinMode(BUZZER_PIN, OUTPUT);
    buzzer(false);

#endif
    pinMode(ADC_PIN, INPUT);
    analogReadResolution(12);
    analogSetPinAttenuation(ADC_PIN, ADC_11db);

    hardStopOutputs();
    uint32_t now = millis();
    lastDrive = lastAux = now;
    lastControl = now;
    lastBattery = now - BATTERY_MS;
    Serial.println("ESP32_READY");
}

void loop() {
    CatFrame frame;
    sampleBattery();
    checkWatchdog(millis());
    // Bound RX work so continuous input cannot starve safety checks.
    for (int n = 0; n < 128 && Serial.available() > 0; ++n) {
        if (parser.feed(static_cast<char>(Serial.read()), frame)) {
            handleFrame(frame);
        }
    }
    updateControl();
    updateBuzzer();
    emitTelemetry();
}
#endif  // ROVER_VERIFIED_OUTPUTS
