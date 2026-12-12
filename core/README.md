# Portable C and C++ core

`rone_core` is an allocation-free C99 library with a thin, exception-free C++11 facade. It requires an IEEE-754 32-bit `float`, fixed-width integers, and the C math library. There are no OS, ROS, heap, thread, filesystem, or JSON dependencies. Caller-owned arrays support 1–16 modules. Software fixtures have been tested; real hardware timing and mechanics remain unqualified.

## Build and verify

```sh
cmake -S core -B build/core -DBUILD_TESTING=ON
cmake --build build/core
ctest --test-dir build/core --output-on-failure
```

Link `rone_core` or `rone::core` and include `rone/rone.h`. Installed CMake consumers can use `find_package(rone CONFIG REQUIRED)` and link `rone::core`. A standalone MCU build can compile `src/rone.c` directly with `include/` on its include path and its platform math library. The tests include two executable examples: `examples/embedded.c` and `examples/native.cpp`.

## Units and physical coordinates

All public control values are SI: metres, seconds, radians, and metres per second. Body axes are +x forward, +y left, +z up, with positive yaw counterclockwise. `rone_target.steering_angle_rad` is a **physical bounded joint angle**, not a wrapped heading. `speed_mps` is wheel-ground linear speed with a sign. A negative speed combined with a pi-rotated heading represents the same wheel velocity vector.

The supported configuration range is at most −225°..+225°. Standard operation is −pi..+pi. Wider ranges require `experimental_extended_range` and session reference confirmation in the runtime. Configured narrower ranges are supported; the solver returns `RONE_RANGE` if no equivalent heading fits. At rest, steering retains its previous target.

`rone_target_frames` maps physical steering angle to motor position as `angle * direction + zero_offset`, where zero offset is in the motor's coordinate system. Feedback is `(motor_position - zero_offset) * direction`. With an explicitly established session reference, use `rone_target_frames_referenced`, which additionally subtracts `state.steering_reference_offset_rad` from the physical angle before conversion; the controller always uses this version. RS04 steering is direct drive. R1 motor driver commands and feedback use signed motor RPM. Apply the motor-to-wheel ratio once.

## Kinematics

```c
rone_target next[RONE_MAX_MODULES];
int result = rone_solve(modules, count, measured, previous,
                        vx, vy, yaw_rate, dt, &limits, next);
```

The solver computes each module's planar velocity, searches physically valid equivalent steering angles with optional drive reversal, adds a small reversal hysteresis, scales the whole set to the maximum wheel speed, and applies steering-rate, drive-acceleration, and measured-angle cosine alignment. Angle selection uses the measured physical joint coordinate. Output stays in configured bounds. Alignment can reduce drive speed faster than the normal acceleration ramp when necessary. Drive ramps and steering movement introduce transient differences from the ideal chassis twist.

The function has no hidden history: supply the previous returned targets on the next call. Measured states must be fresh. The standalone solver does not own timestamp validation; the controller below does. It rejects nonfinite inputs and leaves output unchanged on error. `rone_shape_target` applies the same shaping to a direct single-module target, without reinterpreting the requested physical angle.

## CAN codec

RS04 and R1 motor driver use extended classical CAN. Each output frame holds at most eight bytes.

`rone_decode` produces a timestamped `rone_event`. Unknown frames produce `RONE_EVENT_NONE`; malformed frames produce an error. RS04 feedback and parameter replies must target host 253. RS04 Type-0 identities use destination 254; their source field is vendor-dependent and must not be treated as a verified persistent node ID. Associate discovery responses with a serialized outstanding identity request.

Use monotonic receipt timestamps for each R1 motor driver V3.03-1 extended frame. The group for node n begins at 0x1801E001 + 3n. Motor 2 comes first, then Motor 1. All multi-byte values are big-endian.

| Offset | Payload |
| --- | --- |
| 0 | Reserved byte, temperature, two signed 16-bit RPM values, unsigned 16-bit decivolts |
| 1 | Two unsigned single-turn phases (0–4095), unsigned 32-bit fault field |
| 2 | Two signed 32-bit multi-turn positions at 4096 counts per motor turn |

### R1 motor driver addressing

Static inspection of `CAN-1000W_69_2Servo_TV4.01_25.10.28_Encoder.bin` (SHA-256 `91d210ca398fbd421aecb0590e0768d00d1f87a62f5467ad41ae70beb972c482`) shows the configured TX base and derived TX+1 and TX+2 at file byte offset `0xDDD4`, with extended CAN mailbox setup at `0xDFE6`. RX is separate. All three feedback IDs move together. Independent feedback assignments are unsupported by this configuration format. See [corner presets and hardware checks](../docs/setup.md#r1-motor-driver-corner-presets).

All three streams must be fresh. Position and speed use the same direction and reduction.

`rone_r1_driver_speed` takes an address offset (0–62), zero-based motor index, signed RPM and enable flag. The JSON profile uses one-based motor numbers. One controller serves one corner. The other output remains disabled.

## Embedded controller lifecycle

1. Verify motor setup, communication timeout and steering limits on the installed devices before setting the configuration flags.
2. Initialize caller-owned `rone_controller` with configuration, limits and a transmit callback. Initialization sends nothing.
3. Call `tick(now)` and ingest timestamped telemetry. While stopped the runtime sends disable frames.
4. Start requires fresh steering and drive telemetry, configuration flags and valid physical reference.
5. Startup serializes steering setup and commands zero RPM while waiting for fresh R1 motor driver feedback.
6. Call `command(vx,vy,wz,now)` repeatedly while running. For direct joint control, call `command_targets` for the entire set in one call. `command_module` intentionally stops the other modules for isolated bench testing.
7. Stop sends three R1 motor driver disable frames and disables steering. Stale feedback, faults, expired commands and steering resets stop the set.

The transmit callback must immediately copy/enqueue the frame and return `0` on success. It must not call back into the controller. Serialize `tick`, `ingest`, and commands in one task; interrupt handlers should enqueue RX frames for that task. Each controller owns its state and can be independently instantiated. Device watchdogs remain necessary if the caller stops ticking or the host loses power. The runtime is cooperative, not a real-time scheduler.

## Reference and reset semantics

For the standard range, fresh startup positions within the interior are usable. Positions within 0.01 rad of either ±pi alias need explicit reference confirmation. Extended travel always requires it. The caller of `rone_controller_confirm_reference` explicitly supplies the **physically established current angle**. The function checks configured bounds and phase agreement within 0.02 rad modulo 2pi, then stores only the needed integer-turn shift in session state. It leaves the measured fractional angle intact and does not modify motor zero.

If a device reports −135° after power-up, an operator or validated hardware reference can explicitly establish that the mechanism physically sits at +225°. The function then stores a +2pi session shift, applies it once to feedback and removes it once from outgoing commands. The raw encoder phase alone cannot establish that fact, and no automatic alias selection is performed. Noncongruent claims such as +200° for a −135° reading are rejected. The host must recreate/reinitialize its controller after transport reconnect, device power-cycle or uncertain offline motion; saved software angle cannot establish the missing turn. Unexpected motor state changes while running clear the session shift and reference and fault the controller. A disabled motor's unchanged status does not itself expose a unique reboot counter, so the library cannot detect every unannounced power cycle while stopped.

## C++ facade and Python binding

`rone/rone.hpp` provides `rone::Controller` and an array-based `rone::solve` wrapper around the same C implementation. See `examples/native.cpp` for a compilable solver call. The facade does not allocate or throw.

`core/python/module.c` builds as `rone_swerve._native`. `solve(modules, measured_angles, previous_targets, vx, vy, wz, dt, max_speed, max_accel, max_steer_rate, max_yaw_rate=1e6)` returns `(angle_rad, speed_mps)` pairs. Each module mapping accepts `x_m`, `y_m`, and either flat bounds or nested `steering` bounds. `shape` uses the same motion shaping for direct targets. CAN helper functions return dictionaries with `arbitration_id`, `data`, and `is_extended`; `decode` returns a timestamped, protocol-tagged dictionary. The Python SDK owns transport and commissioning; it does not reimplement kinematics.

See the [protocol sources](../THIRD_PARTY_NOTICES.md).
