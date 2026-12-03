// SPDX-FileCopyrightText: 2025-2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

/// @file test_ft_relay.cpp
/// @brief The F/T command word rules and the FtRelay mailbox a tool board
/// device shares with the robot.

#include <gtest/gtest.h>

#include "plem/robot_interface/ft_relay.hpp"

namespace plem::robot_interface {
namespace {

// === F/T command word ===

TEST(FtCommandWord, RefusesOnlyTheFactoryResetPattern) {
    EXPECT_TRUE(is_forbidden_ft_command(0x0000FFFF));
    EXPECT_TRUE(is_forbidden_ft_command(0xABCDFFFF));  // high half is irrelevant
    EXPECT_FALSE(is_forbidden_ft_command(0x0000FFFE));
    EXPECT_FALSE(is_forbidden_ft_command(0xFFFF0000));
    EXPECT_FALSE(is_forbidden_ft_command(0x01023A5C));
    EXPECT_FALSE(is_forbidden_ft_command(0x0007BEEF));
}

constexpr uint64_t pack(uint32_t value, uint32_t cycles) {
    return (static_cast<uint64_t>(value) << 32) | cycles;
}

TEST(FtCommandRecord, CountsDeliveredCyclesOfTheSameValue) {
    EXPECT_EQ(next_ft_command_record(pack(0, 0), 0, true), pack(0, 1));
    EXPECT_EQ(next_ft_command_record(pack(0, 41), 0, true), pack(0, 42));
}

TEST(FtCommandRecord, RestartsAtOneWhenTheValueChanges) {
    // Without the value in the same word a reader could pair the new value
    // with the old run's large count and pass its first check at once.
    EXPECT_EQ(next_ft_command_record(pack(0, 5000), 0x01023A5C, true), pack(0x01023A5C, 1));
}

TEST(FtCommandRecord, UndeliveredCycleBreaksTheRun) {
    EXPECT_EQ(next_ft_command_record(pack(7, 99), 7, false), pack(7, 0));
    EXPECT_EQ(next_ft_command_record(pack(7, 0), 7, true), pack(7, 1));
}

TEST(FtCommandRecord, SaturatesInsteadOfWrapping) {
    EXPECT_EQ(next_ft_command_record(pack(0, UINT32_MAX), 0, true), pack(0, UINT32_MAX));
}

// === FtRelay ===

TEST(FtRelay, RefusesEverythingUntilTheBoardMarksItAvailable) {
    FtRelay relay;
    ForceTorqueRaw raw{};
    relay.publish(ForceTorqueRaw{.wrench = {1, 2, 3, 4, 5, 6}, .frame_complete = true});
    EXPECT_FALSE(relay.raw(raw)) << "no sample while unavailable";
    EXPECT_FALSE(relay.set_command(0x01023A5C)) << "no command while unavailable";
    EXPECT_EQ(relay.command(), 0u);
    ForceTorqueCommandRecord record{};
    relay.note_received_frame(0, true);
    EXPECT_FALSE(relay.command_record(record)) << "no command record while unavailable";

    relay.set_available(true);
    ASSERT_TRUE(relay.raw(raw));
    EXPECT_EQ(raw.wrench[5], 6);
    EXPECT_TRUE(raw.frame_complete);
    EXPECT_TRUE(relay.set_command(0x01023A5C));
    EXPECT_EQ(relay.command(), 0x01023A5Cu);
}

TEST(FtRelay, NeverTakesTheFactoryResetPattern) {
    FtRelay relay;
    relay.set_available(true);
    ASSERT_TRUE(relay.set_command(7));
    EXPECT_FALSE(relay.set_command(0x0000FFFF));
    EXPECT_EQ(relay.command(), 7u) << "the refused word leaves the held one";
}

TEST(FtRelay, RecordsEachReceivedFrameAgainstTheWordItCarried) {
    FtRelay relay;
    relay.set_available(true);
    ForceTorqueCommandRecord record{};
    relay.note_received_frame(0, true);
    relay.note_received_frame(9, true);
    relay.note_received_frame(9, true);
    ASSERT_TRUE(relay.command_record(record));
    EXPECT_EQ(record.value, 9u);
    EXPECT_EQ(record.cycles, 2u);
    relay.note_received_frame(9, false);
    ASSERT_TRUE(relay.command_record(record));
    EXPECT_EQ(record.cycles, 0u) << "a lost frame breaks the run";
}

}  // namespace
}  // namespace plem::robot_interface
