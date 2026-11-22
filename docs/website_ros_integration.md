# Website ROS integration and single motor command owner

Local baselines: Hardware `85e9bcb095fe0517677d5c01cf742f862127e717`,
Website `d961af0e67159767ccac42e5717d42166efdc98b`.
No remote writes, firmware upload or physical activation were performed.

The complete setup/security/telemetry guide is in sibling
`DynamuhSim-Website/docs/hardware-integration.md`.

## Ownership and deployment

`ros2/dynamuhsim_navigation/dynamuhsim_control/arbiter.py` is a ROS-independent,
thread-safe single-owner policy. `ros_node.py` is its only final Twist publisher.
The existing `scripts/cmd_vel_bridge_node.py` now delegates to CommandOwner.
`ament_cmake_python` installs this package alongside the established navigation
launch/configs. The native Website bridge imports it when explicitly armed;
Website Docker never imports ROS or this hardware package.

Default `enable_output=false` creates **no** downstream publisher. Conservative
limits are 0.10/0.10 m/s and 0.30 rad/s. Nav2 input remains unstamped `/cmd_vel`;
output remains best-effort depth-1 `/dynamuhsim/cmd_vel`. Nav2 inputs are finite
checked and clamped. Manual input rejects out-of-limit values. Nonzero forwarding
requires a fresh manual lease or an autonomous lease with an accepted owned goal.
Launching Nav2 alone no longer grants motion authority. This deliberate change
prevents the old direct-forwarding path from bypassing Website ownership.

When the native Website bridge owns output, start the existing navigation launch
with `external_command_owner:=true` **only during later operator-supervised
setup**. That option excludes this package's standalone owner from the launch.
Never run teleop/old cmd_vel bridge/another publisher alongside the armed owner.
The node checks subscriber type, publisher conflicts, calibrated diagnostics,
Agent connection and WAITING_ZERO_CMD state. Conflicts invalidate leases. ROS graph
checks do not constitute a distributed lock or network authentication; operators
must verify one publisher before arming and keep DDS on a trusted network.

No command queue is replayed. STOP/mode switch/reconnect clear lease and input;
sequence/dead-man checks prevent stale manual data. Timer output and STOP share a
lock to prevent a computed nonzero command being published after invalidation.
Both lease and last nonzero input expire after 200 ms, independent of Website
backend expiry. Browser key release/blur/hidden/disconnect/route leave revoke the
backend lease. In Auto, ownership heartbeat alone cannot replay an old Nav2 input.
The native bridge additionally requires fresh IMU/encoder data. Losing Nav2
localization/action readiness stops Auto and cancels an owned goal.

When explicitly armed, zero is sent while firmware waits for its reconnect zero
latch. This does not grant a lease. In read-only mode no zero or nonzero output
publisher is created. Shutdown sends zero only when the node is the sole publisher.
STOP requests and applied PWM-zero observation are reported separately; physical
wheel stoppage remains unconfirmed without supervised measurement.

## Firmware compatibility

No firmware source, GPIO, polarity, wheel order, encoder calibration or limits
were changed. Current source has `MOTOR_OUTPUT_ENABLED=true`, confirmed
calibration, radius 0.031 m, 900.8 encoder counts/rev and max PWM 255. Do **not**
use older documents claiming output/calibration/encoders are disabled as evidence
of current safety. The local 300 ms watchdog and WAITING_ZERO_CMD reconnect latch
remain. USB micro-ROS and legacy HTTP/Wi-Fi firmware are separate environments.

No firmware compilation/upload is needed for this software-only change. Existing
host tests use fake GPIO/motor/clock and can be run without ESP32:

```bash
python3 microros/tests/run_tests.py --baseline 85e9bcb095fe0517677d5c01cf742f862127e717
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -I include \
  microros/tests/encoder_test.cpp microros/src/encoder.cpp -o /tmp/dynamuhsim-encoder-test
/tmp/dynamuhsim-encoder-test
```

The optional baseline argument permits isolation checking in a checkout without
the original historical commit; it does not alter firmware behavior.

## Offline node/policy checks

From Website, using its existing test environment:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=backend:.:../DynamuhSim-Hardware/ros2/dynamuhsim_navigation \
  venv/bin/python -m pytest ../DynamuhSim-Hardware/ros2/dynamuhsim_navigation/tests -q
```

These tests replace every ROS module/publisher with fakes; no rclpy Node is
initialized and no DDS traffic or real command is sent. Cases cover default
no-publisher gate, manual/auto exclusion, no Auto before goal acceptance,
sequence, NaN/Inf, limits, STOP, timeout, no stale replay, reconnect, graph conflict
and intended launch exclusion.

Later Jetson build (operator runs manually after review):

```bash
source /opt/ros/jazzy/setup.bash
# From the actual robot workspace, with this package in src:
colcon build --packages-select dynamuhsim_navigation
source install/setup.bash
```

Building does not start drivers or motion. Physical tests require review, secured
wheels, separate Website/bridge enable flags and the operator at emergency STOP.
No autonomous goals should be sent until map/TF/AMCL/action readiness and control
safety have been independently verified on the actual robot.
