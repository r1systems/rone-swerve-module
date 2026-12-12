# RONE ROS 2 integration

The supported software target is ROS 2 Jazzy on Ubuntu 24.04 (amd64/arm64). `rone_ros2` provides a Python SDK gateway, encoder-based wheel odometry, transforms, robot description generation and an optional Nav2 reference. `rone_hardware` provides native `ros2_control` hardware and chassis controller plugins using the same C CAN codecs and bounded swerve solver. Physical timing, motor behavior and odometry accuracy have not been validated on hardware.

Choose exactly one command owner for a CAN bus:

| Launch mode | Communication | Command path |
| --- | --- | --- |
| `gateway` | SDK simulator, Waveshare, SocketCAN, python-can/future adapters | ROS → Python SDK → shared native solver → CAN |
| `native` | Linux SocketCAN or software mock | ROS → `SwerveController` → `SwerveSystem` → shared native core → CAN |

Both modes use the same canonical JSON, joint names and separate ROS odometry component. They never run together in one bringup. SocketCAN implementations share `/tmp/rone-swerve-<channel>.lock`; close the workbench/other owner before switching. A third-party CAN tool can still access the bus and must not independently command the same motors.

## Install from source

After installing ROS 2 Jazzy, run in the repository root:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install build-essential python3-dev python3-venv \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-launch-testing-ros python3-pytest
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -e . colcon-common-extensions pytest
colcon build --base-paths ros2 --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --base-paths ros2 --event-handlers console_direct+
colcon test-result --verbose
```

Keep the SDK and ROS packages from the same checkout/release. The CMake build compiles `core/src` directly; don't copy only `ros2/` into another source tree. Run launch tests locally on Jazzy. Local Windows checks cover the ROS-independent estimator and export tests; they do not establish ROS compilation or hardware compatibility.

## Simulator through the gateway

```bash
ros2 launch rone_ros2 bringup.launch.py mode:=gateway
```

In another sourced terminal:

```bash
ros2 service call /rone/start std_srvs/srv/Trigger '{}'
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/TwistStamped \
  '{header: auto, twist: {linear: {x: 0.1, y: 0.0}, angular: {z: 0.0}}}'
# Stop the publisher with Ctrl-C, then stop explicitly:
ros2 service call /rone/stop std_srvs/srv/Trigger '{}'
ros2 topic echo /odom --once
```

Connecting never commands motion. The SDK command timeout stops a running system when commands disappear. The default example is a software simulation, including its readiness flags; it does not imply a physically commissioned motor.

For legacy unstamped publishers, use `command_type:=Twist` in gateway mode. Stamped commands are the default and required by the native controller and included Nav2 configuration. Commands are body-relative SI `linear.x`, `linear.y`, `angular.z`, with an empty or `base_link` frame. Stamped commands must be current.

## Real adapters and commissioning

Follow the [R1 motor driver setup procedure](../docs/setup.md). Pass the saved profile using `config:=/absolute/path/rone.json`. Configure the SocketCAN bitrate in Linux. Both control paths require external setup and timeout verification plus live telemetry.

For a physically verified steering reference, use `/rone/confirm_reference` (`rcl_interfaces/SetParameters`), with a module name and a **double physical angle in radians**:

```bash
ros2 service call /rone/confirm_reference rcl_interfaces/srv/SetParameters \
  '{parameters: [{name: front_left, value: {type: 3, double_value: 0.0}}]}'
```

This is a session observation, not a persistent calibration flag. Only call it with the actual known physical angle. Default steering travel is ±180°. Near the ±180° alias, and for experimental ±225° travel, an unambiguous startup reference is required. Saved angles never establish a new turn after restart.

## Native ros2_control

```bash
# Software-only mock; uses the same default simulator configuration:
ros2 launch rone_ros2 bringup.launch.py mode:=native

# In another sourced terminal, explicitly activate hardware and controller:
ros2 control set_hardware_component_state rone_system active
ros2 control switch_controllers --activate rone_controller --strict
```

Send the same stamped `/cmd_vel` commands. To stop, stop the command publisher, then:

```bash
ros2 control switch_controllers --deactivate rone_controller --strict
ros2 control set_hardware_component_state rone_system inactive
```

Use SocketCAN with the verified profile for native hardware. The system starts inactive.

Native reference confirmation uses the hardware node's private `~/confirm_reference` service, exposed by ros2_control; locate its fully qualified name with `ros2 service list | grep confirm_reference`. The request format matches the gateway service. Confirm only while hardware is inactive; inspect `<module>_steering_joint/reference_confirmed` in `/dynamic_joint_states` after the next read cycle. The response acknowledges queuing; only the state value confirms validation succeeded.

Shut down native bringup before commissioning in the SDK or workbench. Deactivation retains the CAN connection for feedback.

The native loop uses nonblocking SocketCAN. Confirm the controller-side communication timeout independently before activation.

## Interfaces and odometry

| Interface | Content |
| --- | --- |
| `/cmd_vel` | Stamped chassis command (gateway can opt into `Twist`) |
| `/rone/feedback` | `sensor_msgs/JointState`, one independently timestamped measured steering or drive sample |
| `/joint_states` | Standard measured joint visualization; authoritative per-axis receipt times are in `/rone/feedback` |
| `/dynamic_joint_states` | Native mode: custom per-axis age/sample ID/reference/fault state interfaces |
| `/odom` | Measured wheel odometry, `nav_msgs/Odometry` |
| `/tf` | `odom → base_link` from odometry, physical joint transforms from `robot_state_publisher` |
| `/diagnostics` | Gateway readiness/fault data and odometry validity state |

Native hardware exports steering `position` commands and drive `velocity` commands in physical joint radians and radians/second. Directions, zero offsets and gearing are applied exactly once at the hardware boundary. Native feedback ages preserve original receipt timing through the dynamic-state bridge. These are host receipt timestamps, not hardware-synchronized acquisition timestamps.

The R1 motor driver V3.03-1 multi-turn frame supplies signed counts at 4096 counts per motor turn. Both control paths convert counts to wheel radians using direction and gearing once. The position frame supplies the ROS sample timestamp. Independent RPM and fault streams must remain fresh. Vehicle odometry combines wheel displacement with measured steering. Single-module bringup omits odometry.

Covariance parameters are configurable engineering defaults, not experimentally characterized uncertainty. Tune `position_variance`, `yaw_variance`, `velocity_variance`, `yaw_rate_variance` based on later measurements. There is no sensor fusion or global localization. The standalone odometry node is the sole `odom → base_link` publisher; use `publish_tf:=false` if a future external estimator owns that transform. Single-module bringup omits vehicle odometry.

## Exports and Nav2

The SDK can export canonical JSON, embedded C configuration, ROS YAML and URDF without installing ROS:

```bash
rone export /absolute/path/rone.json /absolute/path/exported
```

To generate a native description locally:

```python
from pathlib import Path
import yaml
from rone_swerve import Config
from rone_swerve.ros_generation import robot_description, controller_parameters

config = Config.load("rone.json").to_dict()
Path("rone-native.urdf").write_text(
    robot_description(config, "socketcan"), encoding="utf-8")
Path("rone-controllers.yaml").write_text(
    yaml.safe_dump(controller_parameters(config)), encoding="utf-8")
```

Bringup generates these artifacts directly from the supplied canonical file. The URDF is a geometric visualization, not a CAD, inertia or collision model. Nav2 requires your robot's actual footprint/overhangs, perception topic(s), a map and `map → odom` localization. These are intentionally not fabricated by the module package.

```bash
ros2 launch rone_ros2 navigation.launch.py \
  config:=/absolute/path/rone.json params_file:=/absolute/path/nav2.yaml
```

The included `config/nav2.yaml` uses MPPI's `Omni` motion model, stamped velocity commands, two-dimensional linear limits and an odometry input. Launch derives speed limits and a conservative wheel-envelope footprint from module geometry. Supply the actual chassis polygon using the `footprint` launch argument, for example `footprint:='[[0.7,0.6],[0.7,-0.6],[-0.7,-0.6],[-0.7,0.6]]'`; this overrides the generated envelope. Adapt the reference to the complete robot before navigation. Navigation activation does not arm the motors: activate the chosen control path explicitly. No simulated laser/map or invented identity `map → odom` transform is published.

## Software acceptance coverage

Pure tests cover forward/lateral/rotating/combined motion, independently timestamped samples, stale recovery, encoder/clock resets, invalid data, degenerate geometry, shared exports and measured-only odometry. Jazzy launch tests exercise both gateway simulation and native mock activation through stamped commands to wheel feedback, odometry and TF. No CAN-connected motor experiment is included.

Upstream contracts: [ros2_control hardware](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/hardware_interface_types_userdoc.html), [Nav2 odometry](https://docs.nav2.org/setup_guides/odom/setup_odom.html), [Jazzy Nav2 configuration](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/params/nav2_params.yaml).

Support and maintainer contact: [RONE issue tracker](https://github.com/r1systems/rone-swerve-module/issues). Package metadata uses a no-reply email; report issues through the tracker.
