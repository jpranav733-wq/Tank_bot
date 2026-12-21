# Tracked rover teleoperation

A local operator station for a tracked material-handling rover. The Jetson service is authoritative for commands, operating state and telemetry. Run both Python processes on one Ubuntu laptop for simulation. The optional USB check uses a serial probe. Both default ESP32 builds leave motor GPIO unconfigured.

## Start the simulator

Use Linux and Python 3.10+. The operator laptop uses PyQt6 and an OpenGL 4.1 desktop driver. The service uses the Python standard library. On Ubuntu, install dependencies from a provisioned package cache, installation media or a connected staging machine. Runtime requires no internet, package registry, cloud service or ROS installation.

```bash
sudo apt install python3 python3-pyqt6 openssh-client g++
```

From the project root, create a local secret once. Use a fresh secret for each team deployment. The following creates an owner-only file and refuses to overwrite an existing one.

```bash
(umask 077; set -C; python3 -c 'import secrets; print(secrets.token_hex(32))' > .rover-token)
export ROVER_TOKEN="$(cat .rover-token)"
python3 -m jetson.server
```

From a second terminal in the same directory:

```bash
export ROVER_TOKEN="$(cat .rover-token)"
python3 -m operator_station.dashboard
```

When **Disarmed** appears, check the operating mode and link in the header. Release all inputs and select **Enable controls**. Keep the dashboard in focus. Simulation sends no motor outputs. The safety strip stays visible when you switch views or open settings.

The dashboard starts all four speed limits at 25%. It locks speed adjustments while a motion control is held. Release the controls to adjust limits. Each new hardware connection caps the limits at 25% until the operator changes them.

| Action | Controls |
| --- | --- |
| Drive and steer | Hold W/S for forward/reverse and A/D for left/right. |
| Speed limit | Use the sliders for 10–100%, select a percentage for 25/50/75/100 presets, or press `[` / `]` for drive speed. |
| Move material | Hold C to run the horizontal conveyor and bucket elevator together. |
| Elevator lift actuator | Hold R to raise or F to lower the bucket elevator carriage (`0`–`100 mm` stroke). |
| Robot connection | While disarmed, use **Settings** or **F1** to edit the host and port (`127.0.0.1:8765` over SSH) and select **Connect**. **Done** returns to driving controls. |
| Use the on-screen controls | Hold a button with the mouse, or Tab to it and hold Enter. Releasing the button or dragging off it ends that input. |
| Inspect the twin | Select **3D**, **Side** or **Top**. Drag or use arrow keys to orbit. Use the wheel or `+`/`-` to zoom. Home restores the original view. |
| Review alerts | Select the alert count or press **F2** to review every active fault and warning. Press **F2** again to return to telemetry. |
| Emergency stop | Press Space or Escape anywhere in the focused dashboard, or select **Emergency stop**. |
| Resume after a stop | Check the area and release all controls. Select **Reset stop**, then separately select **Enable controls**. |

A pending software stop is retried on reconnection. The dashboard reports **Stop pending** until the service acknowledges it. The service watchdog stops an armed simulation after 650 ms without fresh drive commands. Closing the dashboard while armed can latch a link fault. A software stop depends on the computers and link. Use independent physical safety mechanisms during any later hardware integration.

A Linux joystick uses `/dev/input/js0` by default. Supply another with `--joystick /dev/input/js1`. Axes 0/1 steer and drive. Hold button 0 as the enable, button 1 (or 2) for the combined conveyor & bucket elevator, and buttons 3/4 to raise/lower the linear actuator. Keyboard input takes priority on each active axis. Losing dashboard focus requests disarm. Joystick removal while armed also requests disarm. The dashboard reconnects to the service, clears pending actions and requires neutral controls after arming.

The 3D twin follows the December 17–20 assembly photos. The bucket elevator, its sliding carriage and the modeled 100 mm actuator move together. The deck has an open pickup channel. Model dimensions and belt speeds are visual estimates. Verify real clearances and end stops on the assembly before any powered tests.

The reference controller profile warns at 22.2 V and inhibits motion at 21.4 V or on an invalid reading. These values reproduce the existing firmware settings and still need electrical verification. The dashboard distinguishes estimated motor speeds from encoder feedback. A controller stop stays unconfirmed until a fresh report shows the stop flag and zero outputs. A reset requires a separate acknowledgement and a stationary report. It returns to **Disarmed**.

For live video, install the optional Ubuntu package `python3-opencv` on the laptop and launch with `--front-camera SOURCE` and/or `--material-camera SOURCE`. Use the verified rover camera device path on the laptop or a reachable LAN video stream URL from the Jetson. Each view reconnects independently. Unconfigured cameras stay idle.

## Repository

| Directory | Responsibility |
| --- | --- |
| `operator_station/` | Qt dashboard, keyboard and Linux joystick input, acknowledged commands and reconnect logic |
| `jetson/` | Loopback command server, validation, state machine, watchdog, telemetry and optional USB link |
| `esp32_firmware/` | PlatformIO Arduino project, bounded ping parser and acknowledgement firmware |
| `simulation/` | Motor and encoder interfaces, virtual tracks and mechanisms, PID feedback and motion model |
| `configuration/` | Simulation settings, SSH example and pending electrical specification template |
| `tests/` | Unit, localhost TCP, native firmware parser, pseudo-terminal and graphical integration checks |
| `docs/` | Protocol, local deployment, test evidence and hardware integration checklist |

## Operate on the local Wi-Fi network

Use the same code on both machines. The server binds only to Jetson loopback. The operator uses an authenticated SSH local forward and a shared application token. Set up the Jetson account, copy files, verify SSH, test USB independently, then start the tunnel and dashboard. [Deployment and layer checks](docs/deployment.md)

## Verification and integration

```bash
python3 -m unittest discover -v
python3 -m tests.dashboard_smoke
```

The first command requires a C++ compiler, loopback sockets and Linux pseudo-terminals. The second opens a real Qt window and uses an ephemeral local port. [Test results](docs/validation.md)

The safety state machine and transport can be reused when adding sensors and ROS 2 adapters. Hardware-specific values remain unset. [Architecture and protocol](docs/architecture.md) · [Hardware integration checklist](docs/hardware.md)
