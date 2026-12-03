// SPDX-FileCopyrightText: 2025-2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "plem/robot_interface/mode_control.hpp"

namespace plem::robot_interface::test {

/// @brief Minimal IModeControl implementation (NOT an IRobot)
///
/// If a component compiles with this mock, it truly depends only
/// on IModeControl, not IRobot — proving Interface Segregation.
/// Readings: NORMAL safety, BRAKED and still, so motion is not ready; every brake engaged and settled.
class MockModeControl : public IModeControl {
  public:
    [[nodiscard]] StateSnapshot snapshot() const noexcept override {
        return {SafetyMode::NORMAL, RobotMode::BRAKED, RobotMode::BRAKED, false};
    }
    [[nodiscard]] bool motion_ready() const noexcept override {
        return false;
    }
    [[nodiscard]] Brakes brakes() const noexcept override {
        return {.engaged = 0xFF, .pending = 0};
    }
};

}  // namespace plem::robot_interface::test
