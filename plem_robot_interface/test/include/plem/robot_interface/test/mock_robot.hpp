// SPDX-FileCopyrightText: 2025-2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "plem/robot_interface/robot.hpp"
#include "plem/robot_interface/test/mock_mode_control.hpp"

namespace plem::robot_interface::test {

/**
 * @brief Base mock robot for testing
 *
 * Provides sensible defaults for all methods. Tests can override
 * specific methods as needed or use the test helper methods.
 */
class MockRobot : public IRobot {
  public:
    // === Lifecycle (minimal stubs) ===
    void stop() noexcept override {}
    [[nodiscard]] core::Result<void> start() override {
        return core::Result<void>::ok();
    }

    // === Error Handling ===
    void reset_error() override {
        reset_error_called_ = true;
    }

    // === State Queries ===
    [[nodiscard]] size_t dof() const override {
        return 6;
    }

    // === Mode control (MockModeControl's readings) ===
    [[nodiscard]] IModeControl& mode_control() noexcept override {
        return mode_control_;
    }

    // === Tool-board F/T relay (unavailable unless a test marks it) ===
    [[nodiscard]] FtRelay& ft_relay() noexcept override {
        return ft_relay_;
    }

    // === Soft stop (none) ===
    [[nodiscard]] SoftStopChannel* soft_stop_channel() noexcept override {
        return nullptr;
    }

    // === Control cycle ===
    void read(std::span<core::JointActual>) noexcept override {}
    void write(std::span<const core::JointTarget>) noexcept override {}

    // === Test Verification Helpers ===
    [[nodiscard]] bool reset_error_called() const {
        return reset_error_called_;
    }
    void reset_call_flags() {
        reset_error_called_ = false;
    }

  private:
    MockModeControl mode_control_;
    FtRelay ft_relay_;
    bool reset_error_called_ = false;
};

}  // namespace plem::robot_interface::test
