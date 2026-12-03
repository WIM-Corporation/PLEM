# plem_robot_interface

The C++ contract of a PLEM robot: the interfaces the robot stack's ros2_control host and its nodes drive. It is
header-only and depends on `plem_core` alone. Apart from its test doubles, nothing in this repository implements it; the
implementation belongs to the separate robot stack that is not published ([`docs/api-scope.md`](../docs/api-scope.md)).

## What it provides

Headers under `include/plem/robot_interface/`, namespace `plem::robot_interface`:

| Header | What it is |
|---|---|
| `robot.hpp` | `IRobot`: start and stop, fault and protective-stop reset requests, the per-cycle `read()` of joint states and `write()` of joint targets, the tool wrench, and access to mode control, the F/T relay, the soft-stop channel and the monitoring contexts |
| `mode_control.hpp` | `IModeControl`: the robot's mode, safety and brake requests (`IRobot::mode_control()`) |
| `state/robot_mode.hpp` | `RobotMode` (`BRAKED`, `STOPPING`, `TRAJECTORY`, `FREEDRIVE`) and `is_motion_capable()` |
| `ft_relay.hpp` | `FtRelay`: a lock-free mailbox for a tool-mounted force/torque sensor relayed by the tool board — each cycle's sample from the bus loop, and the command word set from non-RT code |
| `soft_stop_channel.hpp` | `SoftStopChannel`: soft-stop requests, notices and status between a non-RT adapter and the control thread |

`test/include/plem/robot_interface/test/` (`MockRobot`, `MockModeControl`) is for tests, not for applications;
[`docs/api-scope.md`](../docs/api-scope.md#headers-installed-for-tests) says when it is installed.

## Build and test

From the repository root (the colcon workspace — [`docs/install.md`](../docs/install.md), section 6):

```bash
colcon build --packages-up-to plem_robot_interface --cmake-args -GNinja -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-select plem_robot_interface && colcon test-result --verbose
```

The tests are gtest suites under `test/`.
