// SPDX-FileCopyrightText: 2025-2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <vector>

#include <plem/core/result.hpp>
#include <plem/core/types/joint_state.hpp>
#include <plem/core/types/tool_wrench_state.hpp>

#include "plem/robot_interface/ft_relay.hpp"
#include "plem/robot_interface/mode_control.hpp"
#include "plem/robot_interface/soft_stop_channel.hpp"
#include "plem/robot_interface/state/robot_mode.hpp"

namespace plem::core::monitoring {
class MonitoringContext;
}

namespace plem::robot_interface {

/**
 * @brief Abstract interface for robot control
 *
 * Defines the contract the ros2_control host and its nodes drive. The
 * robot stack provides the implementation; the other implementations in
 * this package are test doubles (MockRobot).
 *
 * Lifecycle:
 * 1. Create the robot
 * 2. Call start() to begin RT threads (non-blocking)
 * 3. Each control cycle: read(), then write()
 * 4. Robot auto-stops on destruction, or call stop() explicitly
 *
 * @thread_safety This interface is NOT thread-safe.
 *                External synchronization required for concurrent access.
 */
class IRobot {
  public:
    virtual ~IRobot() = default;

    // === Lifecycle ===

    /// @brief Stop the control loops — idempotent and noexcept: a teardown never throws.
    virtual void stop() noexcept = 0;

    /// @brief Start RT threads (non-blocking)
    /// @return ok, or the error naming why the robot did not start
    [[nodiscard]] virtual core::Result<void> start() = 0;

    // === Error Handling ===

    /**
     * @brief Request the servo drive fault reset and the software protective-stop reset
     *
     * A P-STOP whose cause persists is asserted again. The drive fault reset is
     * a request per axis: an axis that is not in FAULT when its next frame is
     * published drops it — including an axis still in FAULT_REACTION_ACTIVE,
     * which needs a new request once it settles into FAULT. Nothing here
     * confirms a pulse went out, and nothing confirms a drive left FAULT.
     * Callers must observe status.
     */
    virtual void reset_error() = 0;

    // === Mode control ===

    /// @brief This robot's mode, safety and brake face (lives as long as the robot).
    [[nodiscard]] virtual IModeControl& mode_control() noexcept = 0;

    // === Tool-board F/T relay ===

    /// @brief The tool board's F/T relay. Always present: a robot without such
    /// a board (or a board without the relay mapping) returns one that stays
    /// unavailable, so every relay call reports "no relay".
    [[nodiscard]] virtual FtRelay& ft_relay() noexcept = 0;

    /// @brief Hand the torque controller this cycle's tool wrench
    /// (Fx, Fy, Fz [N], Tx, Ty, Tz [N·m]; all NaN when the caller holds no
    /// valid value), why it is valid or not (`state` is OK exactly when the six
    /// are finite) and the sensor zeros that may have landed so far. The robot
    /// stamps it on arrival; a plugin that reads the wrench sees NaN (STALE) once
    /// the stamp grows old. Default: no-op (a robot whose controller takes no wrench).
    virtual void write_tool_wrench(const std::array<double, 6>& wrench, core::ToolWrenchState state,
                                   uint32_t zero_seq) noexcept {
        (void)wrench;
        (void)state;
        (void)zero_seq;
    }

    // === Soft stop ===

    /// @brief The soft-stop mailbox between the soft-stop service and this robot's
    /// control loop, or nullptr when this robot has no soft stop (the service
    /// then answers UNSUPPORTED). Lives as long as the robot.
    [[nodiscard]] virtual SoftStopChannel* soft_stop_channel() noexcept = 0;

    // === Monitoring ===

    /// @brief Every monitoring context this robot's threads emit into (for the monitoring
    ///        publisher's queue wiring) — one per producer thread, since a context's queues take one
    ///        producer. Event and RtDiagnostics are drained from every context; RtSample and
    ///        ControllerSignal are one stream each, taken from the first context that
    ///        allocates it — allocate each in one context only. A single-threaded
    ///        implementation returns its one context.
    /// @return The contexts, or empty if monitoring is disabled.
    [[nodiscard]] virtual std::vector<core::monitoring::MonitoringContext*> monitoring_contexts() {
        return {};
    }

    // === State Queries ===

    [[nodiscard]] virtual size_t dof() const = 0;

    // === Control cycle (the ros2_control read() / write() pair) ===

    /// @brief One cycle's read: supervise the mode state machine first, unconditionally (moving
    /// flag, STOPPING completion and backstop, protective-stop edges), then copy the joints'
    /// actual values into @p joints (size = dof()). A failed joint read leaves @p joints as it
    /// was; the supervision has run regardless.
    virtual void read(std::span<core::JointActual> joints) noexcept = 0;

    /// @brief One cycle's write: hand the joint targets (size = dof()) to the RT control loop.
    virtual void write(std::span<const core::JointTarget> targets) noexcept = 0;

    // === Non-copyable ===
    IRobot(const IRobot&) = delete;
    IRobot& operator=(const IRobot&) = delete;

    // === Non-movable ===
    //
    // A robot owns RT threads; it is held through `std::unique_ptr<IRobot>`,
    // never moved.
    IRobot(IRobot&&) = delete;
    IRobot& operator=(IRobot&&) = delete;

  protected:
    IRobot() = default;
};

}  // namespace plem::robot_interface
