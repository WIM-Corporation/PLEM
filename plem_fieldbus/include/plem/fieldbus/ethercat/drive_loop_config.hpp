// SPDX-FileCopyrightText: 2025-2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

/// @file drive_loop_config.hpp
/// @brief DriveLoop's configuration, without the master headers, so a
/// model header can name its defaults without pulling in ecrt.h.

#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include <plem/core/threading/rt_thread_config.hpp>
#include <plem/core/types/control_mode_flags.hpp>
#include <plem/core/types/motion_limit.hpp>

#include "plem/fieldbus/cia402_profile.hpp"
#include "plem/fieldbus/ethercat/brake_logic.hpp"

namespace plem::core::monitoring {
class MonitoringContext;
}

namespace plem::fieldbus::ethercat {

/// Type-erased probe of the host's committed mode word: one atomic load of the
/// host's committed mode state, projected to the brake-relevant bits.
///
/// The probe must read the same lock-free word the host's mode/safety
/// commits write and project both brake-relevant bits from that one load:
/// a flag derived and stored after a commit can be overwritten by a stale
/// writer, a release posted before that store could be discarded against
/// a mode that is committed, and the recovery-lane bit must fold the
/// safety state in (the RT protective_stop flag can rise before the host commits
/// its protective stop safety state, so the mode bit alone would read a stale
/// FREEDRIVE commit as recovery). Reading the commit word itself at
/// consume time has none of these holes. `context` must outlive the RT loop.
/// Without a probe (read == nullptr) the brake consume falls back to the
/// ControlModeFlags pair, correct for a host whose flags are the committed
/// mode word (no separate mode state machine) and for test harnesses.
struct CommittedModeProbe {
    CommittedModeSample (*read)(const void* context) noexcept = nullptr;
    const void* context = nullptr;
};

/// Configuration of the RT loop (DriveLoop::Config).
struct DriveLoopConfig {
    int cycle_time_us = 1000;  ///< Cycle period in microseconds (default: 1kHz)
    plem::core::threading::SchedulingPolicy policy =
        plem::core::threading::SchedulingPolicy::FIFO;  ///< RT scheduling policy
    int rt_priority = 98;                               ///< RT priority (1-99, higher = more priority)
    std::optional<plem::core::threading::CpuAffinity> cpu_affinity = std::nullopt;  ///< Optional CPU pinning

    /**
     * @brief The loop owns the limits (drive layer: a host without a control
     * thread of its own). Arms the RT loop's drive safety step and torque gate
     * (drive_safety.hpp): every cycle the SI actuals are checked by
     * feedback_stop_cause → INTERNAL protective stop; an operator reset
     * (ControlModeFlags::reset_error, consumed here by exchange) clears
     * INTERNAL and EXTERNAL optimistically (a persisting WKC/stale condition
     * re-asserts EXTERNAL next cycle); and torque reaches a drive only while
     * motion_enabled ∧ all_drives_enabled ∧ ¬protective stop (0 Nm otherwise).
     * `effort_limit` is informational here; the drive-side torque clamp is
     * ServoInfo's. The gate reads live flags at the apply point; after an
     * optimistic clear under a persisting WKC fault it is open for one
     * cycle (the WKC watchdog re-asserts after send()). Never pick it for a
     * host whose own control thread works on the same flags: both would
     * consume reset_error and check limits. A CSP host picks Command; a CST host leaves the role empty.
     *
     * `limits` and `stop_decelerations_rad_s2` each hold one entry per axis.
     * Each limit needs lower < upper, a finite velocity limit > 0 (it bounds
     * every speed check and the stop's settle band) and an effort limit > 0;
     * each deceleration (rad/s², request_ramp_stop()) must be finite and >= 0
     * (0 on a cst axis, which does not ramp). The DriveLoop constructor throws
     * std::invalid_argument on a wrong count or value; start() refuses a csp or
     * csv axis whose deceleration is not > 0.
     *
     * Coupling: an axis given ±inf position limits must be built with
     * ServoInfo::position_endless: its position is the endless count, and
     * the only position stop it keeps is that count leaving its domain
     * (UNDECODABLE). The drive layer derives both from one declaration
     * (detail::axis_endless).
     */
    struct Drive {
        std::vector<plem::core::MotionLimit> limits;
        std::vector<double> stop_decelerations_rad_s2;
    };

    /**
     * @brief A host whose own control thread streams a command every cycle
     * and owns the limits, the operator reset and stopping (the robot tier on
     * csp axes).
     * The loop checks and applies the csp/csv commands only: a csp target
     * inside the position limits and within one cycle's travel, a csv target
     * within the velocity limit, both encodable; the torque gate as in Drive.
     * What it finds (a command violation, a position word that does not
     * decode) latches EXTERNAL protective stop and names the axis
     * (LIMIT_STOP). An undecodable axis re-asserts EXTERNAL every cycle and,
     * on the loop's own record, shuts the gate and refuses that axis's
     * release whatever the flags say. The loop never consumes reset_error,
     * never writes INTERNAL and does not check the measured feedback against
     * the limits. The command watch is armed whenever the host has stamped
     * (no release hold, open_command_epoch() unused), and the loop never
     * ramps a stop: no deceleration, and start() does not ask for the Quick
     * stop row (transition 11).
     *
     * `limits` holds one entry per axis, refused by the constructor
     * (std::invalid_argument) on the same rules as Drive's.
     */
    struct Command {
        std::vector<plem::core::MotionLimit> limits;
    };

    /// Who owns the joint limits. std::monostate (the default): the host's own
    /// control thread owns limits and reset; the loop's step does not run and
    /// its gate stays open (cst axes only: start() refuses a csp or csv axis).
    /// One field, so a loop cannot be wired to two owners.
    std::variant<std::monostate, Drive, Command> role{};

    /// The ControlModeFlags the loop shares with the host (protective-stop
    /// latches, motion enable, operator reset). Required: start() refuses
    /// without them. Must outlive the loop.
    plem::core::ControlModeFlags* mode_flags = nullptr;

    /// Per-instance monitoring context for thread-local routing (nullptr = the
    /// process-global default). Must outlive the loop.
    plem::core::monitoring::MonitoringContext* monitoring_context = nullptr;

    /// Committed-mode authority probe (see CommittedModeProbe; default: none).
    CommittedModeProbe committed_mode_probe{};

    /// The joint→brake-group map: empty, or one mask per axis. groups[i] = the
    /// joint mask sharing joint i's physical brake, including joint i. Every
    /// brake op is expanded to whole groups at the sequencing edge: a shared
    /// brake acts on every joint it serves, so a "single joint" op cannot
    /// exist. A partial release would open the gravity-loaded partner without
    /// powering its drive; a partial engage would disable one axis while the
    /// partner holds the brake open, unpowered and unbraked either way. Empty
    /// or all-zero declares nothing: every joint is its own group (one joint
    /// per brake). Otherwise every groups[i] must include joint i, name only
    /// declared joints and equal groups[j] for every joint j it names. The
    /// DriveLoop constructor throws std::invalid_argument on a wrong count or
    /// a mask outside that partition.
    std::vector<uint8_t> brake_groups{};

    /// What the sequence does with a drive that faults mid-transition (see
    /// FaultResetPolicy) and, for BOUNDED_AUTO_RESET, the model's pacing. One
    /// rule decides the pair (validate_fault_reset: NONE ↔ no pacing, BOUNDED
    /// ↔ a valid pacing); the constructor adds the one check only it can make:
    /// the interval must convert to a cycle count that fits uint32 at this
    /// loop's period. A refused pair is std::invalid_argument.
    FaultResetPolicy fault_reset_policy = FaultResetPolicy::NONE;
    std::optional<FaultResetPacing> fault_reset_pacing{};

    /// The controlword held once a release has settled in OPERATION_ENABLED
    /// and the statusword bits that acknowledge it (Cia402OperationEnabledHold;
    /// default: undeclared). It applies to ABSENT axes only (drives without
    /// 0x6060/0x6061): for them the acknowledgement replaces the 0x6061
    /// display as mode evidence. Such an axis is admitted to a release from a
    /// recognized resting state, is granted torque only once acknowledged, and
    /// trips (MODES_OF_OPERATION_MISMATCH) when an acknowledgement it has
    /// shown is lost while enabled. Before the first acknowledgement of an
    /// enable there is no trip and no timeout: the axis stays enabled on the
    /// profile's mode with torque authority withheld. Undeclared = an ABSENT
    /// axis is never admitted. An invalid declaration is std::invalid_argument.
    Cia402OperationEnabledHold operation_enabled_hold{};
};

}  // namespace plem::fieldbus::ethercat
