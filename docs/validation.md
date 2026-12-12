# Validation and release status

This is the initial software preview (0.1.0). Hardware qualification has intentionally not been performed. Software tests establish implementation behaviour, not electrical compatibility, calibrated accuracy or mechanical performance.

## Automated checks

- C core: native C99 and C++ builds, CAN codecs and endian handling, reversal and bounded steering selection, acceleration/rate limits, feedback age and command expiry, controller lifecycle, protocol reply identity, faults/resets, congruent explicit steering reference and reference invalidation.
- Python SDK and workbench tests cover R1 motor driver speed frames, startup and stop, operator verification, RS04 commissioning, profile migration, simulated control, HTTP access and integration exports.
- ROS: wheel-twist least-squares and odometry integration, degenerate geometry, stale/nonfinite feedback, description/parameter generation, gateway and native plugin launch tests in ROS 2 Jazzy.
- Local build commands cover the C core, Python wheels/source archives and the portable Windows workbench. GitHub Actions is disabled by project policy. Do not enable hosted CI or other paid automation without an explicit request.

Run locally:

```sh
python -m pip install -e '.[can,dev]'
python -m pytest
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
# Math/generator tests also run without ROS after adding ros2/rone_ros2 to PYTHONPATH.
python -m pytest ros2/rone_ros2/test
```

ROS launch tests require installed ROS and skip outside that environment. A skipped launch test is not evidence that ROS execution passed. Initial hosted builds were performed before the local-only policy was specified; no further hosted checks are scheduled.

Build and test the portable Windows program locally:

```powershell
./packaging/windows/build-portable.ps1
./.venv/Scripts/python.exe scripts/smoke_workbench_exe.py dist/RONE-Workbench.exe
```

## Hardware qualification to perform later

1. Verify the installed R1 motor driver firmware, motor output, CAN IDs, RPM convention, calibration and controller-side timeout.
2. Confirm RS04 startup/zero modes, firmware register semantics, feedback wrapping, extended physical reference, direction and end-range behaviour on the assembled module.
3. Verify extended CAN traffic, adapter drivers, bitrate, bus load and termination.
4. Verify actual controller save/power-cycle/readback, no-index restart procedure, calibration operation and device watchdog expiry.
5. Check command/feedback units and signs against physical wheel movement, full configured range, loaded rolling radius and gearbox backlash; determine practical limits.
6. Measure loss-of-input, controller reset, host crash, bus interruption and stopping behaviour before allowing unrestricted drive operation.
7. Check ROS odometry and TF against physical motion; tune covariance. Wheel odometry alone does not provide global localization or compensate slip.

These are deferred physical experiments, not extra software warning dialogs. Manufacturing provisioning, labeled harness/product-page assets and commercial performance promises remain separate future work.
