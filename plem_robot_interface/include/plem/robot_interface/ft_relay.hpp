// SPDX-FileCopyrightText: 2025-2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <atomic>
#include <cstdint>
#include <type_traits>

#include <plem/core/threading/seqlock.hpp>

namespace plem::robot_interface {

/**
 * @brief Force/torque sample the tool board relays from a tool-mounted F/T sensor
 *        (RT → non-RT, raw PDO counts — scaling belongs to the consumer).
 *
 * @thread_safety Use with SeqlockData for atomic multi-word access
 * @realtime_safe Trivially copyable, no dynamic allocation
 */
struct ForceTorqueRaw {
    int16_t wrench[6]{};    ///< Fx, Fy, Fz, Tx, Ty, Tz in sensor counts
    uint8_t overload{0};    ///< sensor overload byte, relayed as-is
    uint8_t error_flag{0};  ///< sensor status byte, relayed as-is
    /// The frame this sample came from returned a complete working counter.
    /// False = the master kept the previous input image (lost or partial
    /// frame): every field above may be stale, so the sample is not valid.
    bool frame_complete{false};
};

static_assert(std::is_trivially_copyable_v<ForceTorqueRaw>,
              "ForceTorqueRaw must be trivially copyable for SeqlockData");

/**
 * @brief The tool board's F/T command word as last confirmed on the wire:
 *        the value and how many consecutive frames carrying it came back
 *        with a complete working counter.
 *
 * A frame is accounted when its answer is received — one cycle after it was
 * sent — against the word that frame actually carried. An incomplete working
 * counter (lost frame, slave not operational yet) breaks the run: a pulse sent
 * before the bus reaches OP must not read as delivered. The board acts only on
 * a CHANGE of the word, so a caller pulses it (0 → X → 0) and waits for each
 * value to be delivered long enough. `cycles` saturates at UINT32_MAX.
 */
struct ForceTorqueCommandRecord {
    uint32_t value{0};
    uint32_t cycles{0};
};

static_assert(std::is_trivially_copyable_v<ForceTorqueCommandRecord>,
              "ForceTorqueCommandRecord must be trivially copyable");

/// A command word with the low 16 bits all set is forbidden; set_command()
/// refuses it.
[[nodiscard]] constexpr bool is_forbidden_ft_command(uint32_t value) noexcept {
    return (value & 0xFFFFu) == 0xFFFFu;
}

/// The record packed as (value << 32 | cycles) — one atomic word, so a reader
/// never pairs a new value with the previous value's count.
[[nodiscard]] constexpr ForceTorqueCommandRecord unpack_ft_command_record(uint64_t packed) noexcept {
    return {static_cast<uint32_t>(packed >> 32), static_cast<uint32_t>(packed)};
}

/**
 * @brief Next packed F/T command record.
 *
 * @param prev      previous packed record
 * @param value     the word the accounted frame carried
 * @param delivered that frame's working counter was complete
 * @return same value and delivered → cycles + 1 (saturating); new value and
 *         delivered → 1; not delivered → 0 (the run of delivered cycles broke)
 */
[[nodiscard]] constexpr uint64_t next_ft_command_record(uint64_t prev, uint32_t value, bool delivered) noexcept {
    uint32_t cycles = 0;
    if (delivered) {
        const auto before = unpack_ft_command_record(prev);
        cycles = before.value != value ? 1u : (before.cycles == UINT32_MAX ? before.cycles : before.cycles + 1u);
    }
    return (static_cast<uint64_t>(value) << 32) | cycles;
}

/**
 * @brief Lock-free mailbox between a tool board that relays a flange F/T
 * sensor (RT side: the bus device) and the robot's non-RT F/T API.
 *
 * The device marks the relay available before activation, publishes each
 * cycle's sample, reads the command word it puts on the wire and records
 * which word each received frame carried. The robot reads the sample and
 * the record and sets the command word. Concrete on purpose: one board, one
 * relay — the device and the robot share one instance.
 *
 * @thread_safety One RT writer (the bus loop) and non-RT readers/writers as
 *                marked per member.
 */
class FtRelay {
  public:
    // ── Device side ──

    /// Before activation: every relay entry is mapped.
    void set_available(bool available) noexcept {
        available_.store(available, std::memory_order_release);
    }

    /// RT: this cycle's sample.
    void publish(const ForceTorqueRaw& raw) noexcept {
        raw_.write(raw);
    }

    /// RT: the command word to put on the wire this cycle.
    [[nodiscard]] uint32_t command() const noexcept {
        return command_.load(std::memory_order_relaxed);
    }

    /// RT, once per cycle before read(): the frame just received carried
    /// @p written (the word the previous write() sent) and came back with a
    /// complete (or not) working counter.
    void note_received_frame(uint32_t written, bool wkc_complete) noexcept {
        record_.store(next_ft_command_record(record_.load(std::memory_order_relaxed), written, wkc_complete),
                      std::memory_order_release);
    }

    // ── Robot side ──
    // available() and raw(): RT (the hardware interface's read()). set_command()
    // and command_record(): non-RT.

    [[nodiscard]] bool available() const noexcept {
        return available_.load(std::memory_order_acquire);
    }

    /// Latest sample. False when the relay is unavailable (or a torn read).
    [[nodiscard]] bool raw(ForceTorqueRaw& out) const noexcept {
        return available() && raw_.read(out);
    }

    /// Command word the RT loop writes every cycle. Refuses a forbidden word
    /// (is_forbidden_ft_command) — this setter is the only send path — and
    /// everything while the relay is unavailable.
    [[nodiscard]] bool set_command(uint32_t value) noexcept {
        if (!available() || is_forbidden_ft_command(value)) {
            return false;
        }
        command_.store(value, std::memory_order_relaxed);
        return true;
    }

    /// The command word on the wire and its delivered cycles. False when the
    /// relay is unavailable.
    [[nodiscard]] bool command_record(ForceTorqueCommandRecord& out) const noexcept {
        if (!available()) {
            return false;
        }
        out = unpack_ft_command_record(record_.load(std::memory_order_acquire));
        return true;
    }

  private:
    core::threading::SeqlockData<ForceTorqueRaw> raw_{};
    std::atomic<uint32_t> command_{0};  // non-RT → RT
    std::atomic<uint64_t> record_{0};   // RT → non-RT, next_ft_command_record packing
    std::atomic<bool> available_{false};
};

}  // namespace plem::robot_interface
