// SPDX-FileCopyrightText: 2025-2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

/// @file soft_stop_channel.hpp
/// @brief Request / notice / status channel between the soft-stop adapter (non-RT) and the controller thread.
///
/// One request slot holds a 64-bit token
/// epoch(16) | request_id(32) | state(8); every transition is a CAS on the whole token, so a request read,
/// withdrawn and replaced between the RT thread's read and its claim cannot be claimed under the old token
/// (no ABA). epoch is bumped by each controller-thread start, which invalidates any request posted before it;
/// boot_id is drawn once per channel (per process) so a recreated process is distinguishable too.
///
/// @thread_safety post/withdraw/notify_hold: one non-RT writer (the adapter). begin_epoch/observe/claim and
///                the status write: the controller thread. Readers of status: any thread.
///
/// DOF-independent: goal and end pose are kSoftStopMaxDof wide and carry dof() joints, so the robot contract
/// names no joint count. The enums and their wire names are the vocabulary the controller thread and the
/// service share.
///
/// @realtime_safe RT side: yes — atomics and seqlock only. The constructor is non-RT (getrandom).

#pragma once

#include <sys/random.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <optional>
#include <span>
#include <string_view>

#include <plem/core/threading/seqlock.hpp>

namespace plem::robot_interface::test {
struct SoftStopChannelTestPeer;  // test-only access to the internals
}  // namespace plem::robot_interface::test

namespace plem::robot_interface {

/// Widest joint set a request or a status carries (the uint8_t joint masks address 8 joints).
inline constexpr std::size_t kSoftStopMaxDof = 8;

enum class SoftStopJerkSource : uint8_t {
    MEASURED_ENVELOPE,
    DEFAULT_RAMP
};

/// Why a request was refused or an episode ended. Diagnostic only — callers branch on the outcome, not this.
enum class SoftStopReason : uint8_t {
    NONE,
    NOT_MOVING,     ///< already at rest
    BUSY,           ///< a request arrived while an episode owns the reference
    NOT_TRACKING,   ///< the controller is not tracking a reference it can take over
    INITIAL_DECEL,  ///< already decelerating harder than the stop allows
    PROFILE,        ///< non-finite input
    REVERSAL,       ///< stopping would need to move backward along the path
    CHORD,          ///< stopping travel would not end short of q_goal
    AXIS_LIMIT,     ///< some axis exceeds its jerk / acceleration / velocity limit
    JOINT_LIMIT,    ///< position box leaves [lower, upper]
    DURATION,       ///< the stop would take too long
    SAFETY_PSTOP,
    SAFETY_BRAKED,
    SAFETY_FREEDRIVE,
    SAFETY_STALE_HOLD,
    DEADLINE,        ///< hand-off did not finish in time
    OUTPUT_INVALID,  ///< profile sample was not finite
};

enum class SoftStopPhase : uint8_t {
    IDLE,
    DECELERATING,
    HOLDING
};  ///< owns the reference ⇔ phase != IDLE

/// Episode end as the server maps it (a refused request is CANCEL_FALLBACK, reported per request).
enum class SoftStopOutcome : uint8_t {
    NONE,
    RETURNED,
    CANCEL_FALLBACK,
    ENDED_BY_SAFETY,
    PROTECTIVE_STOP_RAISED
};

/// Wire names — the service carries these strings and the server maps on them; they are defined only here.
[[nodiscard]] constexpr std::string_view soft_stop_jerk_source_name(SoftStopJerkSource j) noexcept {
    return j == SoftStopJerkSource::MEASURED_ENVELOPE ? "MEASURED_ENVELOPE" : "DEFAULT_RAMP";
}

[[nodiscard]] constexpr std::string_view soft_stop_phase_name(SoftStopPhase p) noexcept {
    switch (p) {
        case SoftStopPhase::IDLE:
            return "IDLE";
        case SoftStopPhase::DECELERATING:
            return "DECELERATING";
        case SoftStopPhase::HOLDING:
            return "HOLDING";
    }
    return "UNKNOWN";
}

[[nodiscard]] constexpr std::string_view soft_stop_outcome_name(SoftStopOutcome o) noexcept {
    switch (o) {
        case SoftStopOutcome::NONE:
            return "NONE";
        case SoftStopOutcome::RETURNED:
            return "RETURNED";
        case SoftStopOutcome::CANCEL_FALLBACK:
            return "CANCEL_FALLBACK";
        case SoftStopOutcome::ENDED_BY_SAFETY:
            return "ENDED_BY_SAFETY";
        case SoftStopOutcome::PROTECTIVE_STOP_RAISED:
            return "PROTECTIVE_STOP_RAISED";
    }
    return "UNKNOWN";
}

[[nodiscard]] constexpr std::string_view soft_stop_reason_name(SoftStopReason r) noexcept {
    switch (r) {
        case SoftStopReason::NONE:
            return "NONE";
        case SoftStopReason::NOT_MOVING:
            return "NOT_MOVING";
        case SoftStopReason::BUSY:
            return "BUSY";
        case SoftStopReason::NOT_TRACKING:
            return "NOT_TRACKING";
        case SoftStopReason::INITIAL_DECEL:
            return "INITIAL_DECEL";
        case SoftStopReason::PROFILE:
            return "PROFILE";
        case SoftStopReason::REVERSAL:
            return "REVERSAL";
        case SoftStopReason::CHORD:
            return "CHORD";
        case SoftStopReason::AXIS_LIMIT:
            return "AXIS_LIMIT";
        case SoftStopReason::JOINT_LIMIT:
            return "JOINT_LIMIT";
        case SoftStopReason::DURATION:
            return "DURATION";
        case SoftStopReason::SAFETY_PSTOP:
            return "SAFETY_PSTOP";
        case SoftStopReason::SAFETY_BRAKED:
            return "SAFETY_BRAKED";
        case SoftStopReason::SAFETY_FREEDRIVE:
            return "SAFETY_FREEDRIVE";
        case SoftStopReason::SAFETY_STALE_HOLD:
            return "SAFETY_STALE_HOLD";
        case SoftStopReason::DEADLINE:
            return "DEADLINE";
        case SoftStopReason::OUTPUT_INVALID:
            return "OUTPUT_INVALID";
    }
    return "UNKNOWN";
}

enum class SoftStopSlotState : uint8_t {
    EMPTY,
    POSTED,
    CONSUMED,
    WITHDRAWN
};

struct SoftStopToken {
    uint16_t epoch{0};
    uint32_t id{0};
    SoftStopSlotState state{SoftStopSlotState::EMPTY};
};

[[nodiscard]] constexpr uint64_t soft_stop_pack(SoftStopToken t) noexcept {
    return (uint64_t{t.epoch} << 40) | (uint64_t{t.id} << 8) | static_cast<uint8_t>(t.state);
}

[[nodiscard]] constexpr SoftStopToken soft_stop_unpack(uint64_t word) noexcept {
    return {static_cast<uint16_t>(word >> 40), static_cast<uint32_t>(word >> 8),
            static_cast<SoftStopSlotState>(word & 0xFF)};
}

/// The value the hold notice carries and the episode owns: epoch | request_id. Non-zero for any request id ≠ 0.
[[nodiscard]] constexpr uint64_t soft_stop_notice_key(uint16_t epoch, uint32_t id) noexcept {
    return (uint64_t{epoch} << 32) | id;
}

struct SoftStopPayload {
    uint16_t epoch{0};
    uint32_t request_id{0};
    std::array<double, kSoftStopMaxDof> q_goal{};  ///< the first dof() entries; the rest stay 0
};

/// RT → adapter. The verdict fields answer the latest consumed request; the episode fields describe the
/// request that owns (or last owned) the reference — outcome stays NONE until that episode ends.
struct SoftStopStatus {
    uint64_t boot_id{0};
    uint64_t revision{0};
    uint16_t epoch{0};
    uint32_t verdict_id{0};
    bool accepted{false};
    SoftStopReason verdict_reason{SoftStopReason::NONE};
    uint32_t episode_id{0};
    SoftStopPhase phase{SoftStopPhase::IDLE};
    SoftStopOutcome outcome{SoftStopOutcome::NONE};
    SoftStopReason reason{SoftStopReason::NONE};
    bool settled{false};  ///< held still for the settle time
    bool synced{false};   ///< upstream reference matched the hold for the sync time
    double t_plan{0.0};
    std::array<double, kSoftStopMaxDof> q_end{};  ///< the first dof() entries; the rest stay 0
    SoftStopJerkSource jerk_source{SoftStopJerkSource::DEFAULT_RAMP};
};

/// Field-wise equality ignoring revision (status is written only when this changes).
[[nodiscard]] constexpr bool same_soft_stop_status(const SoftStopStatus& a, const SoftStopStatus& b) noexcept {
    return a.boot_id == b.boot_id && a.epoch == b.epoch && a.verdict_id == b.verdict_id && a.accepted == b.accepted &&
           a.verdict_reason == b.verdict_reason && a.episode_id == b.episode_id && a.phase == b.phase &&
           a.outcome == b.outcome && a.reason == b.reason && a.settled == b.settled && a.synced == b.synced &&
           a.t_plan == b.t_plan && a.q_end == b.q_end && a.jerk_source == b.jerk_source;
}

class SoftStopChannel {
  public:
    /// Draws boot_id (non-RT): getrandom, else CLOCK_REALTIME ns ^ pid. `dof` ≤ kSoftStopMaxDof.
    explicit SoftStopChannel(std::size_t dof) noexcept : dof_(dof), boot_id_(draw_boot_id()) {}

    SoftStopChannel(const SoftStopChannel&) = delete;
    SoftStopChannel& operator=(const SoftStopChannel&) = delete;

    /// Joints a request's goal and the status's end pose carry.
    [[nodiscard]] std::size_t dof() const noexcept {
        return dof_;
    }
    [[nodiscard]] uint64_t boot_id() const noexcept {
        return boot_id_;
    }
    [[nodiscard]] uint16_t epoch() const noexcept {
        return soft_stop_unpack(slot_.load(std::memory_order_acquire)).epoch;
    }

    // ── controller thread ──

    /// At thread start: a new epoch with an empty slot; any earlier POSTED request becomes unclaimable.
    uint16_t begin_epoch() noexcept {
        const auto e = static_cast<uint16_t>(epoch() + 1);
        slot_.store(soft_stop_pack({e, 0, SoftStopSlotState::EMPTY}), std::memory_order_release);
        hold_notice_.store(0, std::memory_order_release);
        return e;
    }

    /// A POSTED request of this epoch whose payload matches its token, or nullopt. Claim it before acting.
    struct Pending {
        uint64_t token{0};
        SoftStopPayload payload;
    };
    [[nodiscard]] std::optional<Pending> observe(uint16_t epoch) const noexcept {
        const uint64_t word = slot_.load(std::memory_order_acquire);
        const SoftStopToken t = soft_stop_unpack(word);
        if (t.state != SoftStopSlotState::POSTED || t.epoch != epoch) {
            return std::nullopt;
        }
        Pending p{word, {}};
        if (!payload_.try_read(p.payload) || p.payload.epoch != t.epoch || p.payload.request_id != t.id) {
            return std::nullopt;
        }
        return p;
    }

    /// POSTED → CONSUMED on the exact token observed. False if anything replaced it in between.
    [[nodiscard]] bool claim(const Pending& p) noexcept {
        uint64_t expected = p.token;
        SoftStopToken t = soft_stop_unpack(p.token);
        t.state = SoftStopSlotState::CONSUMED;
        return slot_.compare_exchange_strong(expected, soft_stop_pack(t), std::memory_order_acq_rel);
    }

    [[nodiscard]] uint64_t hold_notice() const noexcept {
        return hold_notice_.load(std::memory_order_acquire);
    }

    void write_status(const SoftStopStatus& s) noexcept {
        status_.write(s);
    }

    // ── adapter (non-RT, single writer) ──

    /// Post request `id` (≠ 0) in the current epoch. False while another request is still POSTED, or when
    /// `q_goal` does not hold exactly dof() joints.
    [[nodiscard]] bool post(uint32_t id, std::span<const double> q_goal) noexcept {
        uint64_t expected = slot_.load(std::memory_order_acquire);
        const SoftStopToken t = soft_stop_unpack(expected);
        if (id == 0 || q_goal.size() != dof_ || t.state == SoftStopSlotState::POSTED) {
            return false;
        }
        SoftStopPayload payload{t.epoch, id, {}};
        std::copy(q_goal.begin(), q_goal.end(), payload.q_goal.begin());
        payload_.write(payload);
        return slot_.compare_exchange_strong(expected, soft_stop_pack({t.epoch, id, SoftStopSlotState::POSTED}),
                                             std::memory_order_acq_rel);
    }

    /// POSTED → WITHDRAWN for exactly (epoch, id). True = the request is over unconsumed; false = it was
    /// already consumed (or is another request) — read the status.
    [[nodiscard]] bool withdraw(uint16_t epoch, uint32_t id) noexcept {
        uint64_t expected = soft_stop_pack({epoch, id, SoftStopSlotState::POSTED});
        return slot_.compare_exchange_strong(expected, soft_stop_pack({epoch, id, SoftStopSlotState::WITHDRAWN}),
                                             std::memory_order_acq_rel);
    }

    /// The server published the hold for (epoch, id).
    void notify_hold(uint16_t epoch, uint32_t id) noexcept {
        hold_notice_.store(soft_stop_notice_key(epoch, id), std::memory_order_release);
    }

    [[nodiscard]] bool read_status(SoftStopStatus& out) const noexcept {
        return status_.read(out);
    }

  private:
    static uint64_t draw_boot_id() noexcept {
        uint64_t v = 0;
        if (getrandom(&v, sizeof(v), GRND_NONBLOCK) == static_cast<ssize_t>(sizeof(v)) && v != 0) {
            return v;
        }
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        return (static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL + static_cast<uint64_t>(ts.tv_nsec)) ^
               static_cast<uint64_t>(getpid());
    }

    friend struct ::plem::robot_interface::test::SoftStopChannelTestPeer;

    const std::size_t dof_;
    const uint64_t boot_id_;
    std::atomic<uint64_t> slot_{0};
    core::threading::SeqlockData<SoftStopPayload> payload_;
    std::atomic<uint64_t> hold_notice_{0};
    core::threading::SeqlockData<SoftStopStatus> status_;
};

}  // namespace plem::robot_interface
