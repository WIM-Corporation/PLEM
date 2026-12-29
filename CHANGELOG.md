# Changelog

Releases of this repository. Each one is a tag `vX.Y.Z`. Documentation-only updates between releases are not
listed.

## [Unreleased]

## [0.12.2] - 2026-12-29

- The setup wizard's menu 1 no longer writes driver options for the RTL8822CE Wi-Fi card, with which the Wi-Fi was
  reported to keep disconnecting. If you ran an earlier version, run menu 1 again and reboot, or remove
  `/etc/modprobe.d/rtl8822ce-no-powersave.conf` and reboot.

## [0.12.1] - 2026-12-02

- `plem_msgs` adds `action/RunPolicy`, for running a policy once on `/{robot_id}/plem/run_policy`; nothing in this
  tree serves it. The robot stack's policy run is a beta, not yet verified on a robot and not recommended for
  production use. `plem_msgs` now has tests of its own (`test/`); building them needs `ament_cmake_gtest`,
  `ament_cmake_pytest`, `rclcpp` and `rclpy`.
- The setup wizard's email screen, after the device reporting question, links the PLEM Pro product page.
- New package [`plem_robot_interface`](plem_robot_interface/README.md): the header-only C++ contract of a PLEM robot
  (`IRobot`, `IModeControl`), which the separate robot stack implements; apart from its test doubles, nothing in this tree implements or uses it
  ([`docs/api-scope.md`](docs/api-scope.md)).
- `EventType` (`plem_core`) and `RtEvent.msg` (`plem_msgs`) reserve event type 0x63 for an event a higher layer
  defines, next to the slots already left to it.
- `plem_core` adds `ToolWrenchState` (`types/tool_wrench_state.hpp`), an enum the separate robot stack uses for its
  tool force/torque readings; in this tree only `plem_robot_interface` (`IRobot::write_tool_wrench`) uses it, and the
  drive tier does not ([`docs/api-scope.md`](docs/api-scope.md)).
- Breaking: `plem_rt_msgs` and `plem_drive_msgs` are replaced by one package, [`plem_msgs`](plem_msgs/README.md), which
  also carries the robot-level interfaces (it depends on `moveit_msgs` as well). The short type names (`RtEvent` …),
  fields, topics and services are unchanged; the package part of each full type name changes. Update C++ includes and
  namespaces, Python imports and type strings:

  | Before | Now |
  |---|---|
  | `plem_rt_msgs/msg/RtEvent` | `plem_msgs/msg/RtEvent` |
  | `plem_rt_msgs/msg/RtRawBatch` | `plem_msgs/msg/RtRawBatch` |
  | `plem_rt_msgs/srv/SetControlCommand` | `plem_msgs/srv/SetControlCommand` |
  | `plem_drive_msgs/msg/DriveInfo` | `plem_msgs/msg/DriveInfo` |
  | `plem_drive_msgs/msg/DriveStatus` | `plem_msgs/msg/DriveStatus` |

  Read bags recorded with the old names using the release that recorded them.
- Breaking: the C++ API of `plem_core`, `plem_fieldbus` and `plem_drive` renames its main types, and the bus and the
  RT loop take their settings once, when they are set up, instead of through setters (`DriveLoop` keeps
  `set_command_stale_timeout_ns()`). The old names have no aliases: update
  your code and rebuild it against this release. `plem drive`, the Python `plem.drive` API and the messages are
  unchanged, and the drive model file changes only as the two entries after this one say; log lines start with the new
  type names (`[Master]`, `[DriveLoop]`), the RT thread is named `DriveLoop` (was `FieldbusCtrl`), the drive host's
  `bus initialize failed` reads `bus configure failed`, and `DriveLoop` messages name `DriveLoop`, not a controller.

  | Before | Now |
  |---|---|
  | `ethercat::EtherCATBus` (`ethercat/bus.hpp`) | `ethercat::Master` (`ethercat/master.hpp`) |
  | `ethercat::EtherCATController<N>` (`ethercat/controller.hpp`) | `ethercat::DriveLoop<N>` (`ethercat/drive_loop.hpp`) |
  | `ethercat::ControllerConfig` (`ethercat/controller_config.hpp`) | `ethercat::DriveLoopConfig` (`ethercat/drive_loop_config.hpp`) |
  | `core::SharedJointData` (`types/shared_joint_data.hpp`) | `core::JointExchange` (`types/joint_exchange.hpp`) |
  | `set_shared_data()` | the third `DriveLoop` constructor argument, a `shared_ptr<JointExchange<N>>` |
  | `set_mode_flags(flags)` (a `shared_ptr`) | `DriveLoopConfig::mode_flags`: a pointer to the host's `ControlModeFlags`, which must outlive the loop |
  | `get_domain_state()` | `domain_state()` |
  | `reset_all_faults()` | `request_fault_reset()` |
  | `DeviceServo::reset_fault()`, `DeviceServo::set_command()` | `try_request_fault_reset()`, `set_target_torque()` |
  | `BrakeControlInputs::mode_trip` | `stop_trigger` |
  | `ICiA402Bus` (`cia402_bus.hpp`) | removed: the drive host and the RT loop take `ethercat::Master` |
  | `initialize()` | `configure(Setup)`, called once |
  | `set_probe(true)`, then `initialize()` | `probe(Setup)` |
  | `set_cycle_time_ns()`, `set_dc_enable()`, `set_servo_config()`, `set_io_config()`, `set_io_device_factory()`, `set_startup_sdos()`, `set_stored_sdos()`, `set_expected_slave_identity()`, `retain_pdo_mapping_storage()` | the `Master::Setup` fields `cycle_time_ns`, `dc_enable`, `servos`, `io`, `io_device_factory`, `startup_sdos`, `stored_sdos`, `expected_identity`, `pdo_mapping_storage`; the first three have no default, so leaving one out does not compile |
  | `drive::configure_bus()` | fill `Master::Setup` from `build_pdo_mappings()` and `make_servo_info()`, then call `configure()` |
  | `DriveLoop::set_bus(bus)` (a `shared_ptr`) | `DriveLoop(config, master, exchange)`: the loop borrows the `Master` passed to its constructor, which must outlive the loop |
  | `set_monitoring_context()`, `set_committed_mode_probe()`, `set_brake_setup()`, `set_fault_reset_policy()` | the `DriveLoopConfig` fields `monitoring_context`, `committed_mode_probe` (a `CommittedModeProbe{read, context}`), `brake_groups` (empty, or one mask per axis), `fault_reset_policy` and `fault_reset_pacing`; the constructor refuses a value it does not accept (`std::invalid_argument`) |
  | `DriveLoop::set_drive_limits(l)` and `set_drive_stop(d)` after construction | `DriveLoopConfig::role = DriveLoopConfig::Drive{.limits = l, .stop_decelerations_rad_s2 = d}` before construction; the constructor checks it |
  | `ServoInfo` torque limits, `modes_of_operation` and `slave_position` defaulted | must be set: the unset values (NaN, `NO_MODE`, -1) are refused at `configure()`, and `slave_position` is no longer derived from the axis index |
  | IO slaves placed by the bus after the servos | `IOInfo::slave_position` (`int32_t`): set it. Left out it is -1, which `configure()` refuses, as it does a position outside 0..65535 or one where a servo or another IO device is |
  | `EtherCATBusTestProbe`, `EtherCATControllerTestProbe` | `MasterTestProbe`, `DriveLoopTestProbe`; `MasterTestProbe` is a read-only view built from a `const Master&`, not a `Master` subclass, and has no `injected_startup_sdos()`, `injected_stored_sdos()` or `injected_expected_identity()` |

  `configure()` and `probe()` now also refuse, before any master call, a startup SDO on a PDO mapping, PDO assignment
  or sync-manager object, and a declared PDO layout with no output sync manager watchdog; `is_pdo_configuration_object()`
  and `is_core_owned_slave_object()` (`ethercat/config/configuration.hpp`) name those objects, and
  `declares_output_watchdog()` (`ethercat/pdo_layout_validation.hpp`) is the watchdog check. A drive model file was
  already refused for both.
- The bus and `plem drive check` refuse a drive model file whose `startup_sdo` or `stored_sdo` list, or an output
  PDO, names the CiA 402 digital outputs (0x60FE, any channel): on a drive with a brake on a digital output, one write
  could release the brake. A file that 0.11.0 accepted with such an entry is now refused; remove the entry
  ([`docs/cia402-drive-model.md`](docs/cia402-drive-model.md)).
- A drive model file can declare `mode_display_timing: absent` for a drive with no 0x6060/0x6061 objects, so the PDO
  layout no longer has to map them. Such an axis loads but is not admitted into its mode: release is refused with
  `MODES_OF_OPERATION_MISMATCH`.
- `DriveLoopConfig::role` accepts `DriveLoopConfig::Command{limits}`: the role for a host that owns the protective-stop
  reset, the internal stop source and the stop deceleration. The constructor checks the limits as it does for `Drive`.
  On a `csp` axis, a target outside the limits, a step longer than one cycle allows or a target the drive cannot
  encode latches an external protective stop. While an axis's position cannot be decoded, no
  command is applied and that axis's brake is not released; the loop reports it as `LIMIT_STOP` with reason
  `UNDECODABLE`. Command freshness is watched even while motion is off. The loop requires no reset, no internal stop and
  no stop deceleration in this role, and `start()` does not require the drive profile's Quick stop transition (11).
- `DriveLoop` adds `try_request_brake_release()` and `try_request_brake_engage()`: the all-joint brake requests
  without waiting. When another request is being posted they queue nothing and return false, so a real-time caller
  never blocks and can try again on a later cycle; `try_request_brake_release()` also returns false while release
  admission is closed. `request_brake_release()` and `request_brake_engage()` still wait and are for non-real-time
  callers.
- The installed test kit's `FakeEcrt` keeps one master per index: a second `ecrt_request_master()` on a held index
  returns NULL until that master is released or `reset()` runs, and an index of `FakeEcrt::kMaxMasters` or more, or
  the release of a handle the fake never gave out, aborts the test. The call log names the index
  (`release_master(index=N)`).

## [0.11.0] - 2026-11-11

First public release, for Jetson AGX Orin with JetPack 7.2.1 and ROS 2 Jazzy.

- Packages: `plem_core`, `plem_fieldbus`, `plem_drive`, `plem_drive_msgs`, `plem_rt_msgs`
  (Apache License 2.0; `plem_core` also carries an MIT-licensed queue, see [`NOTICE`](NOTICE)).
- `plem drive check` and `plem drive run`, the drive model file ([`docs/cia402-drive-model.md`](docs/cia402-drive-model.md)), the Python
  `plem.drive` API and the `a6b_pair` example. Besides refusing invalid files, `check` warns when an axis's
  `limits.position` reaches past what the drive's 32-bit position can report with its `zero_offset_count` and `flip`,
  and when a slave still has `example_drive.yaml`'s placeholder `vendor_id`.
- The setup wizard for the RT kernel, CPU isolation and the IgH EtherCAT master ([`setup/rt/`](setup/rt/)).
- Build from source: [`docs/install.md`](docs/install.md).
- Optional device reporting, asked once by the setup wizard ([`docs/telemetry.md`](docs/telemetry.md)).
