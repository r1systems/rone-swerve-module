# RONE Swerve Module

Software preview for the [R1 Systems Suspended Swerve Module](https://www.r1-systems.com/products/suspended-swerve-module). Start with simulation, then export the same configuration for your robot.

RONE combines RobStride RS04 steering and an R1 motor driver over CAN-S in a local commissioning workbench, a portable C/C++ library, a Python SDK, and ROS 2 integration. Hardware testing is intentionally deferred: this release implements and tests software behavior without claiming measured hardware performance.

## Quick start

Windows users can run the portable `RONE-Workbench.exe`, which bundles Python and the native core. Build it locally with [the packaging script](packaging/windows/build-portable.ps1); adapter drivers remain vendor supplied. Source installation follows below. Builds and checks run locally.

Install Python 3.10 or newer and a C compiler (Visual Studio Build Tools on Windows, GCC/Clang on Linux). From this checkout:

```sh
python -m venv .venv
# Windows: .venv\Scripts\activate
# Linux/macOS: source .venv/bin/activate
python -m pip install -e '.[can,dev]'
rone-workbench
```

The workbench opens on localhost, uses simulation by default, and works offline. Start with a single module or a standard four-module vehicle, complete the setup steps, then use manual controls, keyboard, or an Xbox controller. See [the setup guide](docs/setup.md) and [integration guide](docs/integration.md).

New configurations default to **1 Mbps classical CAN**. Imported profiles retain their configured rate. Profiles using a retired adapter open in simulation in the workbench. Choose a supported backend in Settings before reconnecting.

### R1 motor driver USB setup

[Program the four corner IDs](docs/setup.md#r1-motor-driver-corner-presets) in Step 02 of the workbench. Try the simulated driver first. For physical setup, use the dedicated USB serial programming cable with CAN disconnected. Review the proposed changes and verify them by readback. The supported driver rates are 100, 250 and 500 kbit/s. Match the CAN bus and workbench settings before use. Physical validation is pending.

## Software included

- Bounded swerve kinematics in a portable C library, with C++ wrapper and Python binding.
- CAN codecs, transport hooks, feedback and embedded control lifecycle.
- SocketCAN, python-can and simulation transports.
- Module discovery, editable IDs, RobStride zero/limits and R1 motor driver telemetry and external setup confirmation.
- One versioned JSON configuration with ROS and embedded C exports.
- Local visual workbench with module/vehicle setup, individual controls, chassis controls, keyboard/gamepad input and live feedback.
- ROS 2 control interfaces, encoder-based wheel odometry, TF, robot description and Nav2 integration examples.

## Steering and motor profile

The default physical steering envelope is +/-180 degrees. Startup must resolve the endpoint alias at exactly +/-180. Extended +/-225 degree travel is experimental: RS04 documentation describes single-turn absolute startup and does not establish recovery of the physical turn after power loss. Extended travel needs an explicitly established reference each session; the tool does not reconstruct cable position from an old saved angle.

R1 motor driver traction requires the three CAN-S V3.03-1 feedback frames. The protocol uses 4096 counts per motor turn independently of the physical encoder specification. See [CAN setup](docs/setup.md) before connecting hardware.

The provisional R1 motor profile uses a nominal 16-inch wheel, 10:1 reduction, and a provisional 1024 PPR quadrature encoder. Encoder resolution/index, pole pairs and electrical calibration limits remain unconfirmed. Simulation accepts the provisional profile; use the R1 motor driver programmer for physical calibration.

## Scope

This is the module software platform. Factory provisioning, product harnesses/kits, physical qualification, measured performance claims and sensor fusion are later work. The core does not depend on ROS; wheel odometry belongs to the ROS package. User hardware supplies the CAN transport and scheduler for embedded integration.

## Build and test

```sh
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
python -m pytest
```

ROS instructions are in [ros2/README.md](ros2/README.md). See [architecture](docs/architecture.md), [validation status](docs/validation.md), and [third-party notices](THIRD_PARTY_NOTICES.md).
