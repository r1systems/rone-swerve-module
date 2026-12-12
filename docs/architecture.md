# RONE software v1 architecture

One module combines RobStride RS04 steering and an R1 motor driver. The standard four-module setup is a convenience; factory provisioning, physical qualification, sensor fusion, and complete harness kits are deferred.

## Ownership and layout

- `core/`: allocation-free portable C99 library, C++ facade, CAN codec, bounded swerve solver, embedded runtime, native Python extension. No OS or ROS dependency.
- `python/rone_swerve/`: versioned JSON configuration, native-core adapter, CAN transports, commissioning, runtime, simulator, exports and CLI.
- `python/rone_swerve/web/` and `workbench.py`: local-only browser workbench; same Python runtime and no duplicated control math.
- `ros2/`: ROS 2 hardware/control, wheel odometry and TF, description, bringup and Nav2 integration.
- `examples/`, `docs/`, `tests/`: executable integration examples, reference docs and software-only verification.

## Shared conventions

SI units; body +x forward, +y left, +z up, positive yaw CCW. Physical steering position is bounded and distinct from periodic wheel heading. Default bounds are [-pi,+pi]; experimental [-225,+225] degrees require explicit reference state and display a persistent explanation of power-cycle ambiguity. Exactly +/-180 is itself a boundary alias: require startup within the interior or an explicit reference when ambiguous. Never infer a new physical turn from a stale saved angle after a controller restart.

Motor encoder convention remains provisional: R1 motor, nominal 16-inch tire, 10 motor turns per wheel turn, provisional 1024 PPR and x4 quadrature, unknown index signal. Pole pairs and electrical calibration/current limits are unknown; hardware calibration needs configured values, simulation is usable immediately.

## Canonical configuration v1

Top-level keys: `schema_version` (1), `name`, `can`, `limits`, `modules`.

`can`: `backend` (simulator/socketcan/waveshare/python-can), `channel` (can0), `bitrate` (1000000), optional `dll_path`, `interface` for python-can.

`limits`: `max_speed_mps`, `max_acceleration_mps2`, `max_yaw_rate_rad_s`, `max_steering_rate_rad_s`, `command_timeout_s`, `feedback_timeout_s`.

Each module: `name`, `x_m`, `y_m`, `wheel_radius_m`, `drive_gear_ratio`, `steering`, `drive`, `encoder`, `motor`.

`steering`: `node_id`, `serial` (nullable), `direction` (+1/-1), `zero_offset_rad`, `min_angle_rad`, `max_angle_rad`, `experimental_extended_range` (false), `configured` (false), `reference_confirmed` (false; session only, never restored from disk).

The R1 motor driver record selects a unique CAN ID offset in `node_id`, output `axis` (1 or 2), direction, firmware label and external verification flags `calibrated` and `watchdog_verified`. Legacy profiles open in simulation with their bitrate and geometry preserved and fresh drive defaults.

`encoder`: `ppr` (1024 placeholder), `quadrature` (4), `index_present` (null), `spec_confirmed` (false).

`motor`: `model` (R1 motor), `pole_pairs` (null), `torque_constant_nm_a` (null), `calibration_current_a` (null), `resistance_calib_max_voltage` (null), `current_limit_a` (null), `voltage_v` (48). No invented electrical limits.

Geometry and identities are separate. Default node IDs are RS04 1..4 and R1 motor driver offsets 0..3. Config validation rejects nonfinite values, duplicate names and node IDs within a protocol, invalid ratios/radii, overlapping positions for vehicle configurations, invalid limits, and unacknowledged extended travel. Zero offsets/directions/gearing must be applied exactly once. Config saves are atomic. Export static embedded C configuration and ROS parameters/URDF from this source; do not require a JSON parser on an MCU.

## Runtime/API contract

Python `Config` supports `from_dict`, `to_dict`, `load`, `save`, `default_vehicle`, `default_module`; `modules` may expose mappings consistently. Public `SwerveSystem(config, transport=None)` supports `connect()`, `disconnect()`, `discover()`, `start()`, `stop()`, `command(vx,vy,wz)`, `command_module(name,angle_rad,speed_mps)`, `tick(now=None)`, `snapshot()`, and commissioning methods. A single receive owner routes responses and timestamped telemetry. Native-core binding must power command kinematics; never duplicate native solver in the GUI.

Snapshot is JSON serializable: `connected`, `running`, `backend`, `fault`, `modules` list with `name`, `steering_angle_rad`, `steering_target_rad`, `drive_position_rad` (wheel), `drive_velocity_rad_s` (wheel), `drive_target_mps`, `steering_received_at`, `drive_received_at`, `ready`, `fault`, `temperature_c`, `bus_voltage_v`; `config` canonical mapping. Receipt timestamps use monotonic seconds; ROS maps to its clock, preserving per-device freshness.

Configure R1 motor parameters and CAN mode externally. RONE records operator verification and checks live telemetry. Steering provisioning and reference checks remain serialized. CAN-S V3.03-1 reports motor position at 4096 counts per revolution. RPM, status and position have independent freshness checks.

## ROS boundary

ROS consumes timestamped measured steering/drive feedback, accepts chassis Twist commands, and owns a separate wheel-odometry component publishing nav_msgs/Odometry and odom -> base_link. Exactly one TF publisher. No sensor fusion or global localization. Include robot description, launch files, diagnostics, generated config and Nav2 example. Software fixtures cover motion equations, asynchronous/stale samples, resets and command/measurement disagreement. Run Jazzy/Ubuntu 24.04 tests locally; runtime hardware performance is unverified.
