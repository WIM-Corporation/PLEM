// SPDX-FileCopyrightText: 2025-2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

/// @file robot_mode.hpp
/// @brief Robot operating modes and safety states

#pragma once

#include <cstdint>
#include <string_view>
#include <type_traits>

namespace plem::robot_interface {

/// @brief Safety-level state (hardware constraints, takes priority over RobotMode)
///
/// uint8_t so the whole mode state packs into one lock-free atomic word
/// (see StateSnapshot).
enum class SafetyMode : uint8_t {
    NORMAL,    ///< All modes allowed
    P_STOP,    ///< Protective stop - BRAKED or FREEDRIVE only
    HW_FAULT,  ///< Hardware fault - BRAKED only
};

/// @brief Operating mode (user-controlled, constrained by SafetyMode)
///
/// TRAJECTORY → FREEDRIVE passes through STOPPING while the controller
/// handover settles. BRAKED requests and transitions from BRAKED/FREEDRIVE
/// are direct — the physical brake is the non-cooperative stop authority.
enum class RobotMode : uint8_t {
    BRAKED,      ///< Brakes engaged
    STOPPING,    ///< Decelerating before mode change
    TRAJECTORY,  ///< Trajectory execution mode
    FREEDRIVE,   ///< Manual guidance mode
};

/// Motion-capable = the modes whose hardware action releases brakes AND
/// whose control law commands holding torque. Outside these modes torque is
/// zero, so an enabled (brake-open) joint would be UNHELD. Fail-closed: every
/// mode not listed refuses a brake release.
[[nodiscard]] constexpr bool is_motion_capable(RobotMode mode) noexcept {
    return mode == RobotMode::TRAJECTORY || mode == RobotMode::FREEDRIVE;
}

[[nodiscard]] constexpr std::string_view to_string(SafetyMode mode) noexcept {
    switch (mode) {
        case SafetyMode::NORMAL:
            return "NORMAL";
        case SafetyMode::P_STOP:
            return "P_STOP";
        case SafetyMode::HW_FAULT:
            return "HW_FAULT";
        default:
            return "UNKNOWN";
    }
}

[[nodiscard]] constexpr std::string_view to_string(RobotMode mode) noexcept {
    switch (mode) {
        case RobotMode::BRAKED:
            return "BRAKED";
        case RobotMode::STOPPING:
            return "STOPPING";
        case RobotMode::TRAJECTORY:
            return "TRAJECTORY";
        case RobotMode::FREEDRIVE:
            return "FREEDRIVE";
        default:
            return "UNKNOWN";
    }
}

/// @brief The whole state machine in one trivially-copyable word.
///
/// Must stay padding-free: the CAS commit compares object bytes, and padding
/// would make logically-equal states compare unequal.
struct StateSnapshot {
    SafetyMode safety{SafetyMode::NORMAL};
    RobotMode mode{RobotMode::BRAKED};
    RobotMode target{RobotMode::BRAKED};
    bool moving{false};

    [[nodiscard]] constexpr bool operator==(const StateSnapshot&) const noexcept = default;
};

static_assert(sizeof(StateSnapshot) == 4, "keep the snapshot one lock-free word");
static_assert(std::has_unique_object_representations_v<StateSnapshot>,
              "compare_exchange compares bytes — the snapshot must be padding-free");

}  // namespace plem::robot_interface
