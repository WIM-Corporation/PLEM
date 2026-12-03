// SPDX-FileCopyrightText: 2025-2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include <plem/core/result.hpp>
#include "plem/robot_interface/state/robot_mode.hpp"

namespace plem::robot_interface {

/// @brief One reading of the brakes (bit 0 = joint 0).
struct Brakes {
    /// 1 = brake engaged, 0 = released — the last confirmed value while the joint's pending bit is set.
    uint8_t engaged;
    /// Joints with an UNSETTLED brake operation (request posted or a CiA 402 sequence active).
    /// Engagement judgements require this clear before trusting `engaged`.
    uint8_t pending;
};

/**
 * @brief The robot's mode, safety and brake face — what the nodes hold.
 *
 * The robot implements it; IRobot::mode_control() hands it out.
 * The cyclic supervision is not here: only the robot's read() drives it, so no
 * node can run the state machine — a TRAJECTORY → FREEDRIVE handover parked in
 * STOPPING completes there, once the robot is measured still.
 *
 * Defaults are the explicit "not supported" refusals; the readings
 * (snapshot(), brakes()) every implementation states itself.
 */
class IModeControl {
  public:
    virtual ~IModeControl() = default;

    /// @brief One consistent read of (safety, mode, target, moving) — the only mode reading.
    [[nodiscard]] virtual StateSnapshot snapshot() const noexcept = 0;

    /// @brief Do commands move the robot now? True in a motion-capable mode once every drive reports Operation
    ///        enabled. A mode commit lands before that: the drives' enable sequence (and any brake release)
    ///        takes a drive-specific time, and commands written in that window do not move the robot.
    [[nodiscard]] virtual bool motion_ready() const noexcept = 0;

    /// @brief Would set_mode(@p target) pass its entry refusals and the transition table now? set_mode may
    ///        still refuse while shutdown closes brake-release admission or while the drives are still
    ///        starting up. Default false: no mode control, paired with the default set_mode's refusal.
    [[nodiscard]] virtual bool can_transition_to(RobotMode target) const noexcept {
        (void)target;
        return false;
    }

    /// @brief Request a mode transition (BRAKED, TRAJECTORY, FREEDRIVE).
    [[nodiscard]] virtual core::Result<void> set_mode(RobotMode target) {
        (void)target;
        return core::Result<void>::error("Mode control not supported");
    }

    // === Brakes ===
    // Brake masks are uint8_t, one bit per joint: at most 8 joints.

    /// @brief Request brake release for the selected joints (bit 0 = joint 0).
    [[nodiscard]] virtual core::Result<void> request_brake_release(uint8_t joint_mask) noexcept {
        (void)joint_mask;
        return core::Result<void>::error("Individual brake control not supported");
    }

    /// @brief Request brake engage for the selected joints (bit 0 = joint 0).
    [[nodiscard]] virtual core::Result<void> request_brake_engage(uint8_t joint_mask) noexcept {
        (void)joint_mask;
        return core::Result<void>::error("Individual brake control not supported");
    }

    /// @brief The brake state and the unsettled operations, read in the one order that never pairs a
    /// settled-looking pending mask with a stale state.
    [[nodiscard]] virtual Brakes brakes() const noexcept = 0;

    /**
     * @brief Joints released together with @p joint's brake, including
     * @p joint itself (bit 0 = joint 0).
     *
     * A module-level brake frees every joint wired to it — a caller
     * sequencing an individual-joint operation must plan with the whole
     * group, not the bare joint (on grouped hardware "target released ∧
     * group partner engaged" is physically unsatisfiable). Default:
     * per-joint brake (singleton mask) — no brake groups. Joints beyond the mask width (8)
     * return 0.
     */
    [[nodiscard]] virtual uint8_t brake_group_mask(uint8_t joint) const noexcept {
        return joint < 8 ? static_cast<uint8_t>(uint8_t{1} << joint) : uint8_t{0};
    }

  protected:
    IModeControl() = default;
};

}  // namespace plem::robot_interface
