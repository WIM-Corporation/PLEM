// SPDX-FileCopyrightText: 2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

/// @file test_run_policy.cpp
/// @brief The generated C++ RunPolicy types: the outcome values and the wire round trip of default messages.

#include <gtest/gtest.h>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

#include "plem_msgs/action/run_policy.hpp"

using RunPolicy = plem_msgs::action::RunPolicy;

// The values are on the wire and in recordings: renumbering one breaks them silently.
TEST(RunPolicy, OutcomesKeepTheirValuesAndADefaultResultNamesNone) {
    using Result = RunPolicy::Result;
    EXPECT_EQ(Result::FINISHED, 1);
    EXPECT_EQ(Result::REJECTED, 2);
    EXPECT_EQ(Result::STOPPED, 3);
    EXPECT_EQ(Result::BRAKED, 4);
    EXPECT_EQ(Result::CANCELED, 5);
    EXPECT_EQ(Result{}.outcome, 0);
}

template <typename T>
void expect_round_trip(const T& msg) {
    rclcpp::Serialization<T> serialization;
    rclcpp::SerializedMessage wire;
    serialization.serialize_message(&msg, &wire);
    T back;
    serialization.deserialize_message(&wire, &back);
    EXPECT_EQ(back, msg);
}

TEST(RunPolicy, DefaultMessagesSerialize) {
    expect_round_trip(RunPolicy::Goal{});
    expect_round_trip(RunPolicy::Result{});
    expect_round_trip(RunPolicy::Feedback{});
}
