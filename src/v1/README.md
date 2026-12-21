# Tank Bot V1 · Physical rover control

V1 lets an operator use a laptop browser to command a tracked rover over Wi-Fi. A Jetson Orin Nano hosts the dashboard and sends commands to an ESP32-S3 over USB. The ESP32 controls two Cytron drivers.

**Commissioning status** — Dashboard login has been demonstrated. End-to-end movement and stopping through this web build still require physical validation. The server defaults to simulation. Select the hardware profile explicitly for real operation.

## System layout

```text
Laptop browser ── SSH tunnel ── Jetson Orin Nano ── USB UART ── ESP32-S3
                                 HTTP + WebSocket    115200 baud    ├─ MD1 · tracks
                                                                   └─ MD2 · material handling
```

| Directory | Purpose |
|---|---|
| [esp32](esp32/) | Arduino sketch, GPIO definitions and serial protocol |
| [server](server/) | Browser service, authentication, command validation, diagnostics and USB link |
| [web](web/) | Operator controls, camera views, telemetry and WebGL digital twin |

## Hardware map

Verify GPIO numbers against the actual board and harness. They are not connector positions.

| Function | Driver channel | PWM / AN | Direction / IN |
|---|---|---|---|
| Left track | MD1 CH1 | GPIO10 | GPIO4 |
| Right track | MD1 CH2 | GPIO11 | GPIO5 |
| Linear actuator | MD2 CH1 | GPIO12 | GPIO6 |
| Conveyor and bucket elevator together | MD2 CH2 | GPIO13 | GPIO7 |

The firmware inverts the left track. Check direction after any rewiring. Confirm independent sign-magnitude PWM mode, common signal ground, zero demand during boot and reset, and suitable protection for the combined load on MD2 CH2.

- GPIO21 is the active-high buzzer signal.
- GPIO3 senses battery voltage through a 100 kΩ upper and 10 kΩ lower divider. Never connect pack voltage directly to GPIO3. Check the divider output with a meter first. Verify boot behaviour because GPIO3 is a strapping pin.
- The reference 6S profile warns at 22.2 V and cuts off at 21.4 V. Confirm compatibility with your pack and retain independent battery protection.

## 1. Prepare the Jetson

These commands assume Ubuntu, a checkout in ~/Tank_bot and the password-based V1 server. Run them on the Jetson. Reuse the existing environment if already installed.

```bash
cd ~/Tank_bot
sudo apt update
sudo apt install python3-venv python3-pip python3-opencv
python3 -m venv --system-site-packages .tankbot_env
source .tankbot_env/bin/activate
python -m pip install aiohttp==3.14.5
cd src/v1
test -f ~/Tank_bot/.dashboard-password && echo "Password file found"
```

The dashboard uses a local password hash in ~/Tank_bot/.dashboard-password. Keep it out of Git. If it is missing, provision a password before starting the server. This first-run command preserves an existing credential.

```bash
python - <<'PY'
import getpass, hashlib, json, os, secrets
from server.auth import PASSWORD_FILE
if PASSWORD_FILE.exists():
    raise SystemExit("Existing password preserved")
password = getpass.getpass("New dashboard password: ")
if not 12 <= len(password) <= 128 or any(c.isspace() for c in password):
    raise SystemExit("Choose 12–128 characters without whitespace")
if password != getpass.getpass("Repeat password: "):
    raise SystemExit("Passwords differ")
salt = secrets.token_bytes(16)
digest = hashlib.scrypt(password.encode(), salt=salt, n=32768, r=8, p=1, maxmem=67108864)
os.umask(0o077)
with PASSWORD_FILE.open("x") as f:
    json.dump({"salt": salt.hex(), "hash": digest.hex()}, f)
PY
```

For optional video, set FRONT_CAMERA and MATERIAL_CAMERA to verified OpenCV device indices or stream sources before starting the server. Keep stream credentials private.

## 2. Check the dashboard without motor power

On the laptop, replace USER and HOST with the Jetson login and address. Keep this terminal open.

```bash
ssh -o ExitOnForwardFailure=yes -L 127.0.0.1:8080:127.0.0.1:8080 USER@HOST
```

In that SSH session run

```bash
cd ~/Tank_bot/src/v1
source ../../.tankbot_env/bin/activate
python -m server.browser --config server/configuration/simulation.json
```

Open [the dashboard](http://127.0.0.1:8080/) on the laptop. Sign in and confirm **SIMULATION** and **DISARMED**. Test key release, emergency stop and focus loss in simulation. Disarm and stop the server with Ctrl+C before opening the serial port.

## 3. Install the ESP32-S3 firmware

**The V1 sketch enables motor outputs.** It defines ROVER_VERIFIED_OUTPUTS as 1 and ROVER_DRIVE_TEST as 0 before including hardware_config.h. The probe-only comments describe a different build. Uploading replaces the existing firmware and can reset the board.

Keep the physical E-stop engaged. Isolate motor and auxiliary power, disconnect driver signals with power off and secure the rover. Keep a known working firmware backup. Connect the ESP32-S3 to the Jetson by USB. Stop any server or serial monitor using the port.

With Arduino CLI and the Espressif ESP32 core installed on the Jetson, identify the device and compile. The example assumes the project's 16 MB flash, octal PSRAM and external USB UART board. Check the module before using these options.

```bash
cd ~/Tank_bot/src/v1
arduino-cli board list
ls -l /dev/serial/by-id/
BOARD='esp32:esp32:esp32s3:CDCOnBoot=default,FlashSize=16M,PSRAM=opi'
arduino-cli compile --fqbn "$BOARD" esp32
```

Only after successful compilation, replace YOUR_DEVICE with the verified USB identifier. Skip this step if the correct firmware is already installed.

```bash
PORT=/dev/serial/by-id/YOUR_DEVICE
arduino-cli upload --verify --fqbn "$BOARD" --port "$PORT" esp32
```

## 4. Select physical hardware

Run from ~/Tank_bot/src/v1 on the Jetson. Preserve existing local settings.

```bash
cp -n server/configuration/robot.example.json server/configuration/local-robot.json
nano server/configuration/local-robot.json
```

Set serial_device to the verified Jetson device path. Confirm mode is esp32 and hardware.protocol is caterpillar. Review motor ratings, speed scales, encoder availability and wiring against the installed machine. Keep hardware.verified false until the electrical checks, independent E-stop, restart protection, actuator limits and firmware profile have been verified. Set it to true only after those checks. The flag records operator verification and cannot inspect the wiring.

Start the hardware service with drive and auxiliary power still isolated.

```bash
cd ~/Tank_bot/src/v1
source ../../.tankbot_env/bin/activate
python -m server.browser --config server/configuration/local-robot.json
```

Sign in through the tunnel. Confirm **ESP32**, a live controller connection, fresh telemetry and a disarmed or stopped state. Compare battery readings with a meter. Resolve any interlock before proceeding. Never substitute simulated telemetry for a controller check.

## 5. Operator controls

| Input | Function |
|---|---|
| Enable / Disable | Arm or disarm |
| W / S | Forward / reverse |
| A / D | Left / right |
| C | Conveyor and elevator together |
| R / F | Raise / lower actuator |
| Space or Escape | Request software emergency stop |
| Drag / scroll | Orbit / zoom the model |

Hold a movement key to request motion. Release it to request zero. The browser adapter limits demand to 10%. Actual motion depends on the controller and load. RPM without encoders and actuator position without feedback are estimates.

### First powered checks

1. Secure both tracks clear of the ground. Keep people clear of moving parts and a second person within reach of the independent physical stop. Leave auxiliary mechanisms isolated for track testing.
2. With power isolated, reconnect only the verified channels. Confirm zero demand and no automatic start before enabling. Stop if any unexpected motion occurs.
3. Test one brief input at a time. Verify direction and stopping on release. Independently validate the physical stop, software stop, focus loss, link loss and restart protection under controlled bench conditions.
4. Verify each auxiliary mechanism separately with guarding and end limits in place before combined operation. Record results before ground operation.

A disconnected browser cannot confirm a stop. Use the physical stop and isolate power if motion is uncertain. The firmware watchdog setting of 650 ms does not guarantee physical stopping time.

## Troubleshooting

| Symptom | Check |
|---|---|
| Browser refuses connection | Confirm the SSH tunnel and server are both running. Use 127.0.0.1 on port 8080. |
| Password rejected | Close other operator tabs. Check the password file belongs to the Jetson user running the server. |
| SIMULATION appears | The server started with the simulation profile. Disarm and restart with the explicit hardware configuration. |
| ESP32 offline | Check the USB data cable, device path, permissions, competing serial processes and installed firmware. |
| No motion | Check state, faults, battery sensing, physical E-stop and driver power. Do not raise speed or bypass interlocks to diagnose a missing signal. |
| Cameras offline | Verify camera sources and OpenCV access on the Jetson. |

## Shutdown

Release all controls, disarm and verify standstill. Isolate motor power before servicing. Stop the Jetson server with Ctrl+C and close SSH with exit.
