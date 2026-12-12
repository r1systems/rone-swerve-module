# RONE SDK and integration guide

RONE uses one canonical robot configuration and one portable C solver. The Python SDK, local workbench and ROS gateway use that solver through the compiled `_native` extension. The C/C++ interfaces can run without Python, a filesystem, JSON parsing or ROS. This release has software fixtures and a CAN simulator; installed hardware, thermal performance and real control rates still require qualification.

## Install and run without hardware

Use Python 3.10 or newer, a virtual environment and a C compiler when building from source:

```sh
python -m venv .venv
# Windows: .venv\Scripts\activate
# Linux: source .venv/bin/activate
python -m pip install -e .
rone init vehicle.json
rone validate vehicle.json
rone simulate --config vehicle.json --seconds 3
rone-workbench --config vehicle.json
```

`rone init module.json --module` creates a single-module configuration. `Config.default_vehicle()` supplies a four-module example; edit its geometry for the actual robot. The 0.2032 m wheel radius is only the nominal 16-inch tire radius. Measure effective loaded radius for odometry. The 10:1 reduction and provisional 1024 PPR ×4 encoder convention are explicit configuration fields. Electrical limits, pole pairs and index availability are deliberately unspecified.

## Python control

```python
import time
from rone_swerve import Config, SwerveSystem

config = Config.default_vehicle()  # simulator; no hardware required
with SwerveSystem(config) as robot:
    robot.start()                # explicit motion session; connect never enables
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        robot.command(0.15, 0.0, 0.1)  # vx, vy [m/s], yaw rate [rad/s]
        robot.tick()
        snapshot = robot.snapshot()
        if not snapshot['running']:
            raise RuntimeError(snapshot['fault'])
        time.sleep(0.02)
    robot.stop()
```

Body axes are +x forward, +y left and +z up; positive yaw is counterclockwise. `command_module(name, angle_rad, speed_mps)` tests one selected module and requests zero drive speed on the others. Both command paths use native acceleration, steering-rate and alignment shaping. A caller must refresh commands and call `tick()` regularly. The timeout checks are cooperative; configured controller watchdogs handle loss of the host or its loop. Python is not a hard real-time execution environment.

`stop()` requests R1 motor driver disable and steering disable for every module, including when another module fails. Expired commands, stale per-device feedback, reported faults, invalid telemetry or an unexpected run-state change stop the session. Reconnection does not resume it. Call methods from one serialized execution context; the workbench supplies a lock and the ROS gateway owns its own loop.

## Feedback and diagnostics

`snapshot()` is JSON serializable and separates measured values from targets:

| Field | Meaning |
| --- | --- |
| `steering_angle_rad` | Measured physical module steering angle after direction/zero mapping |
| `steering_target_rad` | Bounded, rate-limited steering target |
| `drive_position_rad`, `drive_velocity_rad_s` | Signed multi-turn encoder position in wheel radians and independent RPM feedback converted to rad/s |
| `drive_target_mps` | Commanded wheel linear speed |
| `steering_received_at`, `drive_received_at`, `speed_received_at`, `status_received_at` | Independent monotonic receipt timestamps |
| `ready`, `fault`, `steering_mode` | Operational state and actionable failures |

Unknown measurements and receipt times are `None`, not zero. Motor turns are converted using the drive ratio and direction exactly once. Do not apply gearing again in a ROS adapter. Receipt time is a host observation, not synchronized encoder acquisition time. ROS translates these timestamps to its clock and retains separate freshness for steering and drive. Encoder-based odometry still has error from tire deformation, slip and geometry; it is not absolute robot localization.

`requirements(name)` lists missing setup or feedback for that module. `list(robot.journal)` contains a bounded TX/RX CAN record with monotonic time, arbitration ID, frame format, RTR flag and hex payload. `SDKError.details` provides structured context where available.

## CAN adapters

Edit `config['can']` before constructing a system. The workbench, standalone configurators and ROS runtime must not own the same adapter concurrently.

* **Simulator:** `{"backend":"simulator","channel":"can0","bitrate":1000000}`. Simulation does not earn hardware calibration flags.
* **SocketCAN:** `{"backend":"socketcan","channel":"can0","bitrate":1000000}`. Configure the Linux interface bitrate before starting; the SDK does not invoke `sudo` or change network settings. SDK and native ROS ownership coordinate through `/tmp/rone-swerve-can0.lock`.
* **Waveshare:** `{"backend":"waveshare","channel":0,"bitrate":1000000,"dll_path":"C:/path/ControlCANFD.dll"}`. Requires the matching vendor driver, native SDK and process architecture. R1 motor driver and RS04 use extended classical CAN frames. Adapter/OS compatibility must be checked for the exact shipped SKU.
* **Other adapters:** install `python -m pip install -e '.[can]'`, then use `{"backend":"python-can","interface":"pcan","channel":"PCAN_USBBUS1","bitrate":1000000}` with the selected manufacturer's driver. This is an extension point, not a qualification claim for every python-can backend.

For an application-owned driver:

```python
from rone_swerve import CallbackTransport, Frame, SwerveSystem

# send_frame(Frame) enqueues/copies a CAN frame.
# receive_frame(timeout_seconds) returns Frame or None; timestamp must be monotonic.
transport = CallbackTransport(send_frame, receive_frame,
                              open=open_adapter, close=close_adapter)
robot = SwerveSystem(config, transport=transport)
```

The SDK is the sole receiver. Do not run a second receive consumer for logging, telemetry; use the journal/snapshot. Callback transports must preserve standard/extended and RTR flags and implement finite receive timeouts.

## Discover and assign a new module

Run `robot.discover()` to scan RS04 identities and listen for cyclic R1 motor driver telemetry. R1 motor driver entries expose the CAN ID offset. Standard telemetry carries no serial number. Configure R1 motor driver IDs externally as described in [setup](setup.md). Use `assign_ids` for steering only.

## Commissioning

All commissioning actions require a connected, stopped system. They synchronously own the receive loop; pause the ordinary tick loop while calling them.

For a responsive Stop action during a long job, another thread may call `robot.request_cancel()` without acquiring the CAN owner's lock. The receive owner notices the event between bounded receives, aborts the operation and sends the stop frames. Join or serialize with that owner before closing the adapter. A new explicit connect/start/commission operation clears the cancellation request.

| Action | Inputs and result |
| --- | --- |
| `steering_setup` | Uses saved or supplied `direction`, `zero_offset_rad`, angular limits, `current_limit_a`, `speed_limit_rad_s`; writes and verifies CSP mode, watchdog, startup range and controller limits |
| `set_zero` | Establishes mechanical zero on the aligned module and verifies position readback |
| `reference` | `angle_rad`: explicit physical reference for this session, with encoder-phase agreement |
| `drive_setup` | Record external R1 motor driver setup with `setup_verified=True` and `watchdog_verified=True` after verification. Requires fresh fault-free telemetry. |
| `readback` | Read RS04 settings and latest R1 motor driver measurements |
| `save` | Request RS04 persistence. Use the USB programmer for R1 motor driver persistence. |

## Configuration edits and exports

`Config.load/save/from_dict/to_dict` handle schema version 1. Saves use atomic replacement. `old_config.updated(edited_mapping)` invalidates only setup affected by changes: geometry edits preserve motor setup; changed motor/encoder/gearing invalidates drive calibration; changed steering mapping/limits invalidates steering setup. Session reference and its turn offset are never saved or exported. Stop/disconnect the previous runtime before replacing its configuration.

```sh
rone export vehicle.json generated
```

This writes:

* `rone.json`: canonical profile with module positions and identities;
* `rone_config.h`: static `rone_module_config[]` and limits, requiring no JSON parser;
* `rone.yaml`: ROS controller parameters in JSON-compatible YAML syntax;
* `rone.urdf`: joint geometry derived from the same module positions and radii.

The C export carries the profile’s external verification flags. Recheck them against the installed controller before operation.

## Steering travel and reference

Default physical limits are ±180°. Positions near either boundary alias need explicit reference. Experimental ±225° requires its configuration flag and a new physical reference after reconnect or a detected reset. Confirmation asserts the mechanism's actual physical position; it is not an acknowledgment that can be carried between sessions. A measured phase plus explicit physical turn can establish a session offset, but a previously saved angle cannot establish that turn after power loss. No automatic rearming follows reference loss.

## CLI commissioning examples

```sh
rone discover module.json
rone commission module.json module identify
rone commission module.json module steering_setup --params '{"current_limit_a":1.0,"speed_limit_rad_s":0.5}'
rone commission module.json module readback
```

The steering values in this example demonstrate argument syntax, not a validated product tune. Confirm suitable limits for the actual hardware before use. Shell JSON quoting differs on Windows; the workbench provides the same actions as form controls. The CLI saves profile changes after a successful action. `rone simulate` always uses simulation, even if its input profile names a hardware backend.
