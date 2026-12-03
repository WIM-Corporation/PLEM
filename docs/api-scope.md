# Public API scope

Most of the installed headers are what `plem drive run` and `plem.drive` use, and so are the interfaces `plem_msgs`
lists under "RT host" and "Drive bus". This page lists the rest: surface that exists for a separate stack, and headers installed only for
tests.

## Surface for a separate, non-public stack

These packages are also the base layer of a separate robot stack that is not published; code comments call it "the
robot tier" or "a higher-layer host". The surface below exists for that stack; unless an item says otherwise, this tree does not exercise it:

- `plem_msgs` also carries that stack's interfaces: everything its [`README.md`](../plem_msgs/README.md) lists under
  "Robot". The drive bus neither publishes nor serves them.
- In `RtRawBatch`, `command_position` on an axis that is not `csp` and `command_velocity` on an axis that is not
  `csv` are always 0: they report a motion target the drive bus never writes.
- `SetControlCommand`'s `free_drive` is always refused, and `ControlModeFlags::freedrive_enabled` is never set by the
  drive host.
- The `ControllerSignal` and `RtDiagnostics` monitoring streams are not allocated by the drive host.
- `freedrive_enabled`, `ControllerSignal` and `RtDiagnostics` are marked in their headers as internal: not part of
  the public API, they may change without notice.
- `plem_core`'s `ToolWrenchState` (`types/tool_wrench_state.hpp`) is that stack's vocabulary for why a tool
  force/torque reading is valid or not; in this tree only the robot contract `plem_robot_interface` uses it
  (`IRobot::write_tool_wrench`), and the drive tier does not.
- `plem_robot_interface` (`IRobot`, `IModeControl`) is that stack's robot contract. Its implementation is not
  published; apart from its test doubles, nothing in this tree implements or uses it.
- `AxisSpec`'s `position_before_enable_index` and `position_reads_zero_until_loaded` are set only by that stack; a
  drive model file does not carry them. That stack reads `DriveLoop::release_unready_joints()` before it commits a
  motion mode; it is evaluated only on a bus with a drive that reads 0 until loaded.
- `DriveLoopConfig::Command` (a role where the host's own control thread owns the limits, the operator reset and
  stopping, and the loop checks only the commands it applies) and `DriveLoop::try_request_brake_release()` /
  `try_request_brake_engage()` (brake requests that queue nothing instead of waiting while another request is being
  posted) exist for that stack; this tree tests them, but the drive host uses `Drive` and the waiting brake requests.
- That stack builds its own bus with `plem_drive`'s `bus_setup.hpp` and `models/validation.hpp` (the drive host uses
  them too), and the drive bus leaves `Master::Setup::io_device_factory` empty.

## Headers installed for tests

- `plem_core`: `test/include/plem/core/test/seqlock_data_test_peer.hpp` (`plem::core::test::SeqlockDataTestPeer`, a
  peer that freezes a `SeqlockData` writer mid-write).
- `plem_fieldbus`: the headers under `test/include/` (`<plem/fieldbus/test/…>`, namespace `plem::fieldbus::test`: the
  fake IgH master's controls, test probes and fixtures) and the `plem_fieldbus_fake_master` library, a stand-in for
  the IgH master.
- `plem_robot_interface`: the headers under `test/include/` (`<plem/robot_interface/test/…>`: `MockRobot` and
  `MockModeControl`, test doubles of the contract).

They are for tests, not for applications. The default colcon build, which has `BUILD_TESTING` on, installs them;
`-DBUILD_TESTING=OFF` leaves them out. Some of `plem_drive`'s tests include `plem_fieldbus`'s, so they build only
against a `plem_fieldbus` built with `BUILD_TESTING` on.
