// SPDX-FileCopyrightText: 2025-2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <span>
#include <utility>
#include <vector>

#include <plem/core/result.hpp>
#include <plem/core/types/tri_state.hpp>

#include <ecrt.h>

#include "plem/fieldbus/ethercat/device_base.hpp"
#include "plem/fieldbus/ethercat/io_device_factory.hpp"
#include "plem/fieldbus/ethercat/servo/device.hpp"

namespace plem::fieldbus::test {
class MasterTestProbe;  // test-only observation (plem/fieldbus/test/, not a release header)
}  // namespace plem::fieldbus::test

namespace plem::fieldbus::ethercat {

/**
 * @brief A CiA 402 servo + IO device set on one IgH EtherCAT master (one
 * master index, one instance). Owns the master and domain, initializes and
 * activates the master, registers and configures servo and IO devices, and
 * runs the cyclic PDO exchange.
 */
class Master {
  public:
    explicit Master(unsigned int master_index = 0);
    ~Master();

    // Owns the master reservation: a copy would release it twice.
    Master(const Master&) = delete;
    Master& operator=(const Master&) = delete;
    Master(Master&&) = delete;
    Master& operator=(Master&&) = delete;

    /// @brief A Setup field with no default: leaving it out of the
    /// initializer does not compile (an aggregate member is otherwise
    /// value-initialized silently). Converts implicitly from T, so
    /// `.servos = infos` reads plainly.
    template <class T>
    struct Required {
        Required(T v) : value(std::move(v)) {}  // NOLINT(google-explicit-constructor): see above
        T value;
    };

    /**
     * @brief Everything the bus needs before it acquires the master, handed
     * over once (configure() or probe()). The three Required fields have no
     * default; the rest default to "none".
     */
    struct Setup {
        /// Active control period [ns]. The bus derives its master send
        /// interval from it, and DC uses it as the frame-alignment divisor
        /// (SYNC0 must be an integer multiple of it; the SYNC0 cycle itself is
        /// the drive's registered constant, never this period). 0 = not given:
        /// the bus keeps the 1 ms default, and enabling DC is refused.
        Required<uint64_t> cycle_time_ns;

        /// Enable EtherCAT distributed clocks (DC). When enabled, configure()
        /// runs Step 4.5 before master activation: ecrt_slave_config_dc() on
        /// every servo (SYNC0 cycle = ServoInfo::dc_sync0_cycle_ns, the
        /// drive's sync cycle; shift = ServoInfo::dc_sync0_shift_ns) and the
        /// servo with the lowest ring position is selected as the explicit DC
        /// reference clock. A slave declaring dc_write_cycle_time gets that
        /// cycle as a U32 startup SDO on its 0x1C32:02 (once per slave); the
        /// drive's 0x1C32 is never read. A cycle the drive cannot run is the
        /// drive's to refuse, at PREOP→SAFEOP or as a sync error that drops
        /// the slave out of OP (documented for some drives and the reference
        /// slave stack, not a guarantee for every drive); the AL status code
        /// is in the kernel log. configure() fails fast when a servo's
        /// dc_assign_activate or dc_sync0_cycle_ns is unregistered (0), when
        /// the cycle is not an integer multiple of the bus period, when the
        /// master refuses to reserve the cycle-time write, or when
        /// cycle_time_ns is 0. Off: PLEM configures no synchronization; the
        /// drive runs its own setting.
        Required<bool> dc_enable;

        /// Servo configurations for all joints. Empty is refused.
        Required<std::vector<ServoInfo>> servos;

        /// Caller storage the ServoInfo::pdo_mapping pointers point into,
        /// kept alive for this bus's whole lifetime (type-erased). The
        /// declared-PDO-mapping contract requires the mapping objects to
        /// outlive the bus, and the code that built it does not own the bus
        /// for its whole life, so it alone cannot guarantee that. Released only
        /// when the bus itself is destroyed, after every device.
        std::vector<std::shared_ptr<const void>> pdo_mapping_storage{};

        /// IO slave configurations (none = no IO devices), each at its own
        /// ring position (refused on a servo's or another IO's). Every IO
        /// slave needs io_device_factory.
        std::vector<IOInfo> io{};

        /// The creation path for IO devices: during configure(), every IOInfo
        /// is served by one factory call with IODeviceContext{live master,
        /// ring position, IOInfo, bus period}; the result joins io_devices()
        /// (configure_PDOs, configure_after_domain and the RT hooks via the
        /// DeviceBase virtuals). A null return, a throw, an IO with no
        /// factory, or a factory with no IO fails configure() (refused,
        /// master released).
        IODeviceFactory io_device_factory{};

        /// Servo-slave startup SDO writes, one ordered list per servo slave
        /// (none = none). configure() refuses, before any master contact, a
        /// list for a position that hosts no configured axis and a write
        /// StartupSdo::is_valid() rejects; it then reserves every write in
        /// list order (Step 4, before activation) and logs each one.
        std::vector<SlaveSdos> startup_sdos{};

        /// The values each servo slave's drive must have stored (drive-model
        /// schema §4.9; none = nothing is read). configure() refuses, before
        /// any master contact, a list for a position that hosts no configured
        /// axis and a value StartupSdo::is_valid() rejects. After the identity
        /// check it reads each value by blocking upload (init context only)
        /// and warns on a difference or a failed read; it never refuses over
        /// one and never writes. An object in the slave's output process data
        /// or a PDO mapping/assignment object is not read (one WARN each).
        /// PLEM sets no timeout of its own: a read still queued in the master
        /// ends on a signal (which ends the whole check; configure() carries
        /// on); once the transfer runs, only IgH's CoE handling bounds it (a
        /// per-step response timeout while the slave's mailbox stays empty),
        /// so a slave that keeps answering with other mailbox traffic can hold
        /// the start.
        std::vector<SlaveSdos> stored_sdos{};

        /// What the approval record claims each servo slave is (drive-model
        /// schema §6; none = no identity is checked). configure() refuses,
        /// before any master contact, an entry for a position that hosts no
        /// configured axis. Once the master is acquired (an independent step
        /// before any configuration, DC on or off), it reads every declared
        /// value (SII serial from the slave info; CoE 0x1009 and 0x100A by
        /// blocking upload, init context only) and refuses on a mismatch or
        /// on a declared value it cannot read: a verified record binds motion
        /// to the drives it was made on.
        std::vector<SlaveExpectedIdentity> expected_identity{};
    };

    /**
     * @brief Configure and start the bus once: validate `setup` (Step 0),
     * acquire the master, register and configure the servo and IO devices,
     * and activate the master.
     * @return ok, or an error whose message names the cause and the fix
     *         (the bus does not log it; the caller reports it once). A refusal
     *         after the master was acquired releases it first; a bus that
     *         already holds its master refuses a second call.
     */
    [[nodiscard]] core::Result<void> configure(Setup setup);

    /**
     * @brief Check the drives as configure() does: the configuration
     * (Step 0), the slaves on the ring and their model (Step 3) and the
     * expected identities (Step 3.5), then release the master and return.
     * Nothing is written to a drive or activated, so nothing can move.
     */
    [[nodiscard]] core::Result<void> probe(Setup setup);

    /**
     * @brief The last configure() or probe() was refused only for identity
     * values a bench at these drives would replace (Step 3.5: serial,
     * revision, 0x1009, 0x100A, scanned PDO mapping digest, or one of them
     * unreadable), not for another model, a missing slave, drives in a
     * different order from the record's (a recorded serial of another slave at
     * this position), or a version read failing with -EIO and no SDO abort
     * (the bus, not the record).
     */
    [[nodiscard]] bool identity_rebenchable() const noexcept;

    /**
     * @brief The pdo_mapping_digest configure() or probe() cached for the
     * scanned slave at ring `position`: the value Step 3.5 compares a record
     * with and the INFO line prints. "" for a declared slave, a position
     * without a servo, or before the call. Written only by that call (non-RT,
     * before activation); read it after the call returned.
     */
    [[nodiscard]] std::string scanned_pdo_mapping_digest(uint32_t position) const;

    /// @brief The active period configure() resolved: Setup::cycle_time_ns, else 1 ms.
    [[nodiscard]] uint64_t cycle_time_ns() const noexcept {
        return cycle_time_ns_;
    }

    /// @brief Whether Setup::dc_enable was set (RT loop hoists this)
    [[nodiscard]] bool dc_enabled() const noexcept;

    /**
     * @brief One DC synchronization step (RT hot-loop, call right before send())
     *
     * Issues the IgH DC triple: ecrt_master_sync_reference_clock (push the
     * application time to the reference clock) + ecrt_master_sync_slave_clocks
     * (drift-compensate the chain) + ecrt_master_sync_monitor_queue (queue the
     * drift-monitor datagram processed next cycle by dc_sync_monitor_process()).
     * +3 datagrams on this cycle's frame. No-op while DC is disabled.
     *
     * @realtime_safe Yes: no allocation/blocking; three ecrt datagram queues.
     */
    void sync_distributed_clocks() noexcept;

    /**
     * @brief Process last cycle's DC drift-monitor datagram (RT hot-loop, after receive())
     *
     * @return Drift upper bound [ns]; 0 while DC is disabled; UINT32_MAX =
     *         monitor unavailable this cycle (IgH error sentinel; fold layers
     *         must skip sentinels, not max() them).
     * @realtime_safe Yes: single ecrt read, no allocation/blocking.
     */
    [[nodiscard]] uint32_t dc_sync_monitor_process() noexcept;

    /// @brief Receive data from all devices (cyclic communication)
    void receive();
    /// @brief Send data to all devices (cyclic communication)
    void send();
    void set_application_time(uint64_t app_time_ns) noexcept;
    /// @brief Number of servo devices
    size_t servo_count() const;

    /**
     * @brief Post a CiA 402 fault-reset request on every servo device
     *
     * Posts a request; it does not read servo state and does not touch the
     * wire. Whether a request becomes a controlword bit-7 pulse is decided
     * per axis in the cycle that publishes it (a recognized FAULT is
     * required), and whether the drive then leaves FAULT is decided by the
     * drive over subsequent cycles. Nothing here confirms either.
     *
     * @return Number of servos a request was posted on, not the number of
     *         faulted servos, resets performed, or drives recovered. A
     *         healthy N-axis bus returns N.
     * @note Non-blocking, and callable off the cyclic thread.
     */
    size_t request_fault_reset();

    /**
     * @brief Whether every servo can move: YES only if all are OPERATION_ENABLED
     *
     * UNDEFINED with no servos registered. Protective stop is not reported
     * here; the live safety path is DriveLoop's ControlModeFlags.
     *
     * @note Cyclic thread only: it reads the state machine that thread
     *       writes. Off that thread, read DriveLoop's mirrors
     *       (DriveLoop::statusword(axis), process_data_complete()).
     */
    [[nodiscard]] core::TriState motion_possible() const;

    uint8_t* domain_pd();

    // Device accessors
    const std::vector<std::shared_ptr<DeviceServo>>& servo_devices() const {
        return servo_devices_;
    }

    /// @brief The IO devices, in IOInfo order. The RT loop drives them
    /// through the DeviceBase virtuals.
    const std::vector<std::shared_ptr<DeviceBase>>& io_devices() const {
        return io_devices_;
    }

    /// @brief Domain state snapshot (RT-safe: no allocation)
    struct DomainState {
        uint16_t wkc{0};
        bool wkc_ok{false};
        /// IgH wc_state value: 0=EC_WC_ZERO (no slave responded),
        /// 1=EC_WC_INCOMPLETE (some slaves responded), 2=EC_WC_COMPLETE (all responded).
        uint8_t wc_state{0};
    };

    /// @brief Query current domain state (WKC)
    /// @note RT-safe: reads EtherCAT domain state, no allocation, noexcept
    [[nodiscard]] DomainState domain_state() const noexcept;

    /// @brief A slave configuration's state as the master reports it
    /// (ecrt_slave_config_state).
    struct SlaveState {
        /// 1 INIT, 2 PREOP, 4 SAFEOP, 8 OP; 0 = offline (the master answers
        /// 0 for a slave that is not on the bus), or the query failed
        uint8_t al_state{0};
        /// In OP with this configuration, no reconfiguration pending
        bool operational{false};
    };

    /// @brief Sample the state of every servo's slave: one
    /// ecrt_slave_config_state() per physical slave, copied to every axis it
    /// hosts; out[i] is servo i's slave. A failed query reads as al_state 0,
    /// not operational, like an offline slave. Servos past out.size() are not
    /// sampled.
    /// @realtime_safe Yes: one non-blocking query per slave (the master's
    /// cached state, no master lock), no allocation. The cached state lags the
    /// wire by the master's state machine.
    void sample_servo_slave_states(std::span<SlaveState> out) noexcept;

  private:
    /// configure() and probe(): adopt `setup`, then the steps (probe_ stops after Step 3.5).
    core::Result<void> bring_up(Setup setup);
    /// bring_up() only, after validate_bus_configuration() passed.
    void register_servo(std::shared_ptr<DeviceServo> device_servo);
    /// bring_up() only: each IO device factory result (built with this
    /// bus's live master and the device's slave position). The stored device
    /// joins configure_PDOs(), configure_after_domain() and the RT traversal
    /// (note_received_frame, read/write) through the DeviceBase virtuals.
    void register_io(std::shared_ptr<DeviceBase> device);

    friend class ::plem::fieldbus::test::MasterTestProbe;  // test-only observation (plem/fieldbus/test/, not
                                                           // a release header)

    unsigned int master_index_;
    ec_master_t* master_;
    ec_domain_t* domain_;
    uint8_t* domain_pd_;
    static constexpr uint64_t kDefaultCycleTimeNs = 1'000'000;  ///< period when none is injected
    uint64_t cycle_time_ns_{kDefaultCycleTimeNs};               ///< resolved active period; bring_up() sets it to the
                                                                ///< given value when nonzero, else the default
    uint64_t injected_cycle_time_ns_{0};                        ///< Setup::cycle_time_ns (0 = the 1 ms default applies)
    bool dc_enable_{false};                                     ///< Setup::dc_enable

    /// Retained caller storage (PDO-layout backing graphs). Declared before
    /// the device lists: destroyed after them, so a DeviceServo's raw
    /// pdo_mapping pointer stays valid for the device's whole life.
    std::vector<std::shared_ptr<const void>> retained_pdo_mapping_storage_;

    std::vector<std::shared_ptr<DeviceServo>> servo_devices_;
    std::vector<std::shared_ptr<DeviceBase>> io_devices_;

    // The adopted Setup (an empty servo list is refused)
    std::vector<ServoInfo> injected_servo_config_;
    std::vector<IOInfo> injected_io_config_;
    std::vector<SlaveSdos> injected_startup_sdos_;
    std::vector<SlaveSdos> injected_stored_sdos_;
    std::vector<SlaveExpectedIdentity> injected_expected_identity_;
    bool probe_{false};
    bool identity_rebenchable_{false};
    /// Step 3's pdo_mapping_digest of every scanned slave (position → digest),
    /// what Step 3.5 compares a record's `pdo_mapping_digest` with. A declared
    /// slave has no entry.
    std::vector<std::pair<uint32_t, std::string>> scanned_pdo_mapping_digests_;
    IODeviceFactory io_device_factory_;  ///< IO creation path (required when there is IO)

    core::Result<void> configure_PDOs();
    core::Result<void> configure_SDOs();
    core::Result<void> configure_DC();
    core::Result<void> verify_slave_identity();
    void check_stored_sdos(const std::vector<std::pair<uint32_t, const SlavePdoMapping*>>& layouts);
    void seed_position_before_enable(DeviceServo& servo, uint32_t position, const ServoInfo& info);
    core::Result<void> slave_string_matches(uint32_t position, uint16_t index,
                                            const std::array<char, SlaveIdentity::kVersionLength>& declared,
                                            const char* what);
    core::Result<void> activate_master();
    void release_master() noexcept;
};

}  // namespace plem::fieldbus::ethercat
