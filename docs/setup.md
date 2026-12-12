# Setup and laptop testing

## Install and open

Python 3.10+ is required. Install a compiler for source builds (Visual Studio C++ Build Tools on Windows, GCC/Clang on Linux). From the repository root:

```sh
python -m venv .venv
# Windows PowerShell:
.venv\Scripts\Activate.ps1
# Linux/macOS:
# source .venv/bin/activate
python -m pip install -e '.[can]'
rone-workbench
```

The workbench opens `http://127.0.0.1:8765`. It runs locally and loads no remote fonts, scripts or telemetry. `rone-workbench --no-browser --port 8766 --config my-robot.json` selects another session file. Stop it with Ctrl+C. The default profile and popup preference live in `~/.rone/`. Export a configuration to move it between computers.

The initial connection is **simulation**. Connect and start manual control to explore before hardware is available. No motor parameter guesses are needed for simulation. Simulated calibration never marks a physical controller calibrated.

## Configure a module or vehicle

1. In **Setup & calibration**, choose one module or the four-module layout. Enter the wheelbase, track width and wheel diameter. Positions use metres: x forward, y left; positive yaw is counterclockwise from above. The nominal tire diameter is 0.4064 m; replace it with loaded rolling diameter when measured.
2. Match the adapter and both controllers to the same classical CAN bitrate. RONE defaults to 1 Mbps. The CAN-S V3.03-1 manual specifies 500 kbit/s by default and a 1.5 s communication timeout. Confirm the installed setting.
3. Use one dedicated R1 motor driver per module. Program its [corner preset](#r1-motor-driver-corner-presets) over USB. Four-corner examples use offsets 0–3 and RS04 IDs 1–4.
4. Discover the controllers. Assign the steering ID, select the matching R1 motor driver corner or enter a custom offset, select Motor 1 or Motor 2 and save the profile. The other motor output is disabled on every command.
5. Verify motor calibration, CAN speed mode, direction, RPM scaling and communication timeout externally. Connect and confirm setup with fresh, fault-free R1 motor driver telemetry. This records the operator’s verification. CAN-S does not read back the USB settings.
6. Enter steering current and speed limits from the intended mechanism and RS04 specification. Configure steering. Align the wheel to physical forward and set its current position as zero. Establish a known physical reference when needed, then save to controllers. Save results require a later power-cycle/readback before persistence is considered verified.
7. Move to the next module and repeat. Export the completed integration bundle. Connecting and commissioning one module does not require the other vehicle corners to be online; driving the complete vehicle requires its configured modules to be available.

Use the inline prerequisite messages to resolve missing values or ordering. There are no repeated acknowledgement checkboxes. Motion has one popup with **Start**, **Start & don’t show again**, and **Cancel**. Restore it under settings. Missing configuration, stale feedback, actuator faults and unresolved references remain actual control prerequisites.

## R1 motor driver corner presets

The workbench sets the profile offset only. Use the R1 motor driver USB configurator to write the controller. Avoid legacy Driver roles, which can overlap RONE IDs. See the [firmware evidence](../core/README.md#r1-motor-driver-addressing).

| USB role | RONE offset | Command RX | Speed TX (base) | Status TX | Position TX |
| --- | --- | --- | --- | --- | --- |
| RONE front left | 0 | `0x1801E600` | `0x1801E001` | `0x1801E002` | `0x1801E003` |
| RONE front right | 1 | `0x1801E601` | `0x1801E004` | `0x1801E005` | `0x1801E006` |
| RONE rear left | 2 | `0x1801E602` | `0x1801E007` | `0x1801E008` | `0x1801E009` |
| RONE rear right | 3 | `0x1801E603` | `0x1801E00A` | `0x1801E00B` | `0x1801E00C` |

With one controller isolated at a time, read its complete configuration in the R1 motor driver USB configurator. Choose the RONE role and click **Apply CAN role preset**. Check the CAN control mode, extended frames and bitrate. Review the full configuration before saving over USB. Power-cycle, read back RX and TX base and verify all three feedback frames on the isolated bus before combining modules. The configurator supports 100, 250 and 500 kbit/s. Match RONE, the adapter and steering controllers to the actual bus rate. RONE defaults to 1 Mbps.

## Steering range and reboot behaviour

Standard travel is ±180°. RS04 reports a single-turn absolute startup position; exactly ±180° still has an alias. Optional ±225° appears as experimental in the UI and configuration. After each reconnect/reset, explicitly establish its physical reference. A user-entered physical angle must agree with encoder phase modulo a turn. The software keeps that reference only for the session and clears it on reset/fault; it never infers cable position from a saved angle.

After power cycling, verify that the controller retained its settings. Recommission any replacement before enabling it.

## Manual control and recordings

The overview shows measured and commanded steering, wheel speed and module status. Use vehicle sliders or individual module angle/speed controls. Keyboard controls are W/S forward/back, A/D left/right and Q/E rotation. Xbox uses the left stick for translation, right stick for rotation and B for stop. Press a controller button for the browser to detect it. Space and the visible stop button stop motion; leaving the overview, losing focus, losing the gamepad or allowing commands to expire stops the session.

Manual control begins at zero command. The runtime applies configured speed, acceleration and steering-rate limits. Stop is immediate drive disable/idle, not a guaranteed mechanical brake. Host-process failure relies on verified device watchdog configuration. Physical stopping behaviour is part of later hardware qualification.

**Live telemetry → Download diagnostic recording** exports timestamped module history, session events and a bounded raw CAN journal. Receive times use the host monotonic clock; they are not synchronized device acquisition timestamps. The integration bundle contains canonical JSON, a generated C header, ROS controller parameters and URDF. The ROS launch generator adds native hardware interfaces when selected.

## Current motor profile

The intended hub is an R1 motor: nominal 16-inch tire and 10:1 gearing. The proposed 1024-pulse motor-shaft quadrature encoder means 4096 decoded counts per motor turn and 40960 per wheel turn at ×4 decoding. If the vendor's “1024” already denotes decoded counts, select the corresponding interpretation. Encoder wiring/index, pole pairs, torque constant and electrical limits await the actual motor specification. The advertised torque and speed variants are not software operating limits.

The selected bundle USB-CAN adapter will be added when identified. Factory provisioning, companion harnesses and four-module kits are later product work. This release does not conduct or certify physical motor tests.
