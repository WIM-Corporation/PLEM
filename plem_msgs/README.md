# plem_msgs

The ROS 2 interfaces of the PLEM platform, in one package: what every RT host publishes and serves (the drive bus
in `plem_drive` and a robot host built on the same RT loop), the drive bus's own status, and the robot-level
control, motion, gripper, controller tuning and calibration interfaces.

## What it provides

Each file's comments describe its fields, their units and their ranges.

### RT host (the drive bus and a robot host)

| Interface | What it carries |
|---|---|
| `msg/RtEvent` | Discrete RT events (deadline misses, communication errors, state transitions, faults) with RT monotonic time stamps. Event codes, severities and stop reasons are message constants |
| `msg/RtRawBatch` | Every RT cycle's data (up to 8 axes per sample; each batch states its own `axis_count`), in batches of K samples, best effort |
| `srv/SetControlCommand` | Flags `release_brake`, `protective_stop`, `reset_error`, `free_drive` (the drive bus refuses `free_drive`). A protective stop in the same request as a release wins: only the stop runs, and the response is `success=false` and names what was dropped |

### Drive bus

| Interface | What it carries |
|---|---|
| `msg/DriveInfo` | Facts that do not change while the bus runs: the PDO mapping digest per slave and the declared mode of operation per axis. Published once, latched |
| `msg/DriveStatus` | Protective-stop source, whether every drive is in Operation enabled in its declared mode, brake state, the statusword per axis — at a low constant rate, for level checks, not for timing |

### Robot

| Interface | What it carries |
|---|---|
| `msg/RobotMode` | Robot operating mode (BRAKED, STOPPING, TRAJECTORY, FREEDRIVE, ERROR) |
| `msg/SafetyMode` | Safety state (NORMAL, PROTECTIVE_STOP) |
| `msg/MotionTarget` | A motion goal: joint or Cartesian target, speed and acceleration scales, motion intent, planning budget, path constraints |
| `msg/GripperStatus` | Gripper width, effort, grip detection and fault state |
| `msg/JogStatus` | Jog engine state: session, last step result, joints at a limit, scene synchronisation, singularity proximity |
| `msg/RtDiagnostics` | RT control-cycle timing and bus cycle health, aggregated over a window of about one second |
| `msg/RtMonitorStats` | Health of the RT monitoring path itself (queue fill, drop totals) |
| `msg/ControllerParamDescriptor` | One tunable parameter advertised by the active controller |
| `msg/ControllerSignalDescriptor` | One telemetry signal advertised by the active controller |
| `msg/ControllerManifest` | The active controller's tunable parameters and telemetry signals, latched |
| `msg/ControllerTelemetryBatch` | A batch of K controller telemetry samples at the full control-cycle rate |
| `action/SetMode` | Change the robot mode |
| `action/SetJointBrake` | Engage or release the brakes of chosen joints |
| `action/PlanTrajectory` | Plan a trajectory to a `MotionTarget` |
| `action/RunPolicy` | Run a policy once: the robot follows a policy server's actions until the run ends. Beta: not yet verified on a robot, not recommended for production use |
| `action/TuneB0` | Online tuning session of one joint's controller gain |
| `action/CalibrateCameraExtrinsic` | Hand-eye camera extrinsic calibration session |
| `srv/SaveCameraExtrinsic` | Save the last calibration result after the operator has reviewed it |
| `srv/SoftStop` | Soft stop of a hold-to-run move: request, withdraw, query |
| `srv/RequestLane` | Hand the TRAJECTORY mode over between the streaming and the planned controller |

## Compatibility

- **The version moves with the platform.** `plem_msgs` is released with every PLEM release under the same version
  number; there is no separate interface version. Use the `plem_msgs` of the PLEM release you talk to.
- **A field change needs every consumer rebuilt.** Adding, removing, renaming or moving a field changes the wire
  layout; a node built from the old definition cannot be relied on to match or to decode the new one. When an upgrade
  changes a definition, rebuild every node and tool that uses that type, and read bags recorded before the change with
  the release that recorded them.
- **Renamed and removed types are listed in `CHANGELOG.md`**, in the release that changes them.

## Dependencies

`std_msgs`, `geometry_msgs`, `builtin_interfaces`, `trajectory_msgs`, `moveit_msgs`, `rosidl_default_generators` and
`rosidl_default_runtime` (`package.xml`), resolved by `rosdep`. The tests also need `ament_cmake_gtest`,
`ament_cmake_pytest`, `rclcpp` and `rclpy`.

## Build

From the repository root (the colcon workspace — [`docs/install.md`](../docs/install.md), section 6):

```bash
colcon build --packages-up-to plem_msgs --cmake-args -GNinja -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

`test/` checks the generated `RunPolicy` types in C++ and Python; `plem_drive`'s tests use the interfaces it carries.

## Documentation

`README.md` and [`docs/`](../docs/) at the root of this repository; [`docs/getting-started.md`](../docs/getting-started.md) shows the topics and the
service in use.
