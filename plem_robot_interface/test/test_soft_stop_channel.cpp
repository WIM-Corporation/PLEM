// SPDX-FileCopyrightText: 2025-2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <memory>

#include "plem/robot_interface/soft_stop_channel.hpp"

namespace plem::robot_interface {
namespace {

constexpr std::array<double, 2> kGoalA{1.0, 2.0};
constexpr std::array<double, 2> kGoalB{-3.0, 4.0};

/// The dof() joints a kSoftStopMaxDof-wide array carries; the tail must stay zero.
std::array<double, 2> joints(const std::array<double, kSoftStopMaxDof>& wide) {
    for (std::size_t i = 2; i < kSoftStopMaxDof; ++i) {
        EXPECT_EQ(wide[i], 0.0) << "entry " << i << " is past dof()";
    }
    return {wide[0], wide[1]};
}

TEST(SoftStopChannel, token_round_trips) {
    constexpr SoftStopToken t{0xBEEF, 0xDEADBEEF, SoftStopSlotState::WITHDRAWN};
    constexpr auto u = soft_stop_unpack(soft_stop_pack(t));
    static_assert(u.epoch == t.epoch && u.id == t.id && u.state == t.state);
    static_assert(soft_stop_notice_key(1, 1) != 0);
}

TEST(SoftStopChannel, post_observe_claim_once) {
    SoftStopChannel ch{2};
    const uint16_t e = ch.begin_epoch();
    ASSERT_TRUE(ch.post(7, kGoalA));
    const auto p = ch.observe(e);
    ASSERT_TRUE(p);
    EXPECT_EQ(p->payload.request_id, 7u);
    EXPECT_EQ(joints(p->payload.q_goal), kGoalA);
    EXPECT_TRUE(ch.claim(*p));
    EXPECT_FALSE(ch.claim(*p)) << "a request is consumed once";
    EXPECT_FALSE(ch.observe(e)) << "CONSUMED is no longer pending";
    EXPECT_FALSE(ch.withdraw(e, 7)) << "a consumed request cannot be withdrawn — read the status";
}

TEST(SoftStopChannel, post_refused_while_another_is_posted_and_id_zero) {
    SoftStopChannel ch{2};
    ch.begin_epoch();
    EXPECT_FALSE(ch.post(0, kGoalA));
    EXPECT_FALSE(ch.post(1, std::array{1.0})) << "a goal carries exactly dof() joints";
    EXPECT_FALSE(ch.post(1, std::array{1.0, 2.0, 3.0}));
    ASSERT_TRUE(ch.post(1, kGoalA));
    EXPECT_FALSE(ch.post(2, kGoalB));
}

// A is read, withdrawn, B is posted, then the claim of A runs: it must fail, and the next observe sees B with
// B's payload — never A's goal under B's token or B's goal under A's.
TEST(SoftStopChannel, aba_withdraw_repost_cannot_consume_old_payload) {
    SoftStopChannel ch{2};
    const uint16_t e = ch.begin_epoch();
    ASSERT_TRUE(ch.post(1, kGoalA));
    const auto a = ch.observe(e);
    ASSERT_TRUE(a);
    ASSERT_TRUE(ch.withdraw(e, 1));
    ASSERT_TRUE(ch.post(2, kGoalB));
    EXPECT_FALSE(ch.claim(*a));
    const auto b = ch.observe(e);
    ASSERT_TRUE(b);
    EXPECT_EQ(b->payload.request_id, 2u);
    EXPECT_EQ(joints(b->payload.q_goal), kGoalB);
    EXPECT_TRUE(ch.claim(*b));
}

TEST(SoftStopChannel, stale_withdraw_no_effect) {
    SoftStopChannel ch{2};
    const uint16_t e = ch.begin_epoch();
    ASSERT_TRUE(ch.post(1, kGoalA));
    ASSERT_TRUE(ch.withdraw(e, 1));
    ASSERT_TRUE(ch.post(2, kGoalB));
    EXPECT_FALSE(ch.withdraw(e, 1)) << "withdrawing an old id must not touch the new request";
    EXPECT_FALSE(ch.withdraw(static_cast<uint16_t>(e + 1), 2)) << "wrong epoch";
    const auto b = ch.observe(e);
    ASSERT_TRUE(b);
    EXPECT_EQ(b->payload.request_id, 2u);
}

TEST(SoftStopChannel, restart_invalidates_pending_by_epoch) {
    SoftStopChannel ch{2};
    const uint16_t e1 = ch.begin_epoch();
    ASSERT_TRUE(ch.post(1, kGoalA));
    const uint16_t e2 = ch.begin_epoch();
    EXPECT_NE(e1, e2);
    EXPECT_FALSE(ch.observe(e2)) << "a request posted before the restart is not claimable";
    EXPECT_FALSE(ch.observe(e1));
    EXPECT_FALSE(ch.withdraw(e1, 1));
    ASSERT_TRUE(ch.post(2, kGoalB));
    const auto p = ch.observe(e2);
    ASSERT_TRUE(p);
    EXPECT_EQ(p->payload.epoch, e2);
}

TEST(SoftStopChannel, restart_clears_hold_notice) {
    SoftStopChannel ch{2};
    const uint16_t e = ch.begin_epoch();
    ch.notify_hold(e, 3);
    EXPECT_EQ(ch.hold_notice(), soft_stop_notice_key(e, 3));
    ch.begin_epoch();
    EXPECT_EQ(ch.hold_notice(), 0u);
}

// Process recreation is a new channel: its boot_id differs (a stale handle from the old process is detectable).
TEST(SoftStopChannel, process_recreation_changes_boot_id) {
    auto first = std::make_unique<SoftStopChannel>(2);
    const uint64_t id1 = first->boot_id();
    first.reset();
    const SoftStopChannel second{2};
    EXPECT_NE(id1, 0u);
    EXPECT_NE(second.boot_id(), id1);
}

TEST(SoftStopChannel, status_round_trips) {
    SoftStopChannel ch{2};
    SoftStopStatus s;
    s.revision = 5;
    s.verdict_id = 9;
    s.q_end[0] = kGoalB[0];
    s.q_end[1] = kGoalB[1];
    ch.write_status(s);
    SoftStopStatus out;
    ASSERT_TRUE(ch.read_status(out));
    EXPECT_EQ(out.revision, 5u);
    EXPECT_EQ(out.verdict_id, 9u);
    EXPECT_EQ(joints(out.q_end), kGoalB);
    EXPECT_TRUE(same_soft_stop_status(s, out));
    out.revision = 6;
    EXPECT_TRUE(same_soft_stop_status(s, out)) << "revision is not content";
    out.synced = true;
    EXPECT_FALSE(same_soft_stop_status(s, out));
}

}  // namespace
}  // namespace plem::robot_interface
