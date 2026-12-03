# RtDiagnostics.msg - RT control-cycle diagnostics, aggregated over a window
#
# Per-cycle timing of the control thread and cycle health of the EtherCAT bus,
# aggregated over a window of about 1 s, for timing budgets and visualization.
# A volatile diagnostics channel (/rt_diagnostics), separate from the safety and
# lifecycle events on /rt_events.
#
# Per-cycle data is on /rt_raw (RtRawBatch). This message carries window statistics
# only and is published at about 1 Hz (the window size follows the control period —
# see window_cycles).

# Header with ROS time (filled by Non-RT publisher)
std_msgs/Header header

#===============================================================================
# Aggregation Window
#===============================================================================
uint64 window_start_monotonic_ns    # window start [ns] (CLOCK_MONOTONIC)
uint64 window_end_monotonic_ns      # window end [ns] (CLOCK_MONOTONIC)
uint32 window_cycles                # cycles in the window (default 1000 = 1 s @ 1 kHz)
uint32 cycle_period_target_us       # configured cycle period [us] (constant, 1 kHz = 1000)

#===============================================================================
# Control thread — control loop timing
#===============================================================================
# ctrl_cycle_duration = read + safety checks + compute + write (sleep excluded).
# ctrl_compute_duration = the control law alone (wall-clock).
float32 ctrl_cycle_duration_max_us      # cycle duration, max [us]
float32 ctrl_cycle_duration_mean_us     # cycle duration, mean [us]
float32 ctrl_compute_duration_max_us    # control law duration, max [us] (0 when nothing was computed in the window)
float32 ctrl_compute_duration_mean_us   # control law duration, mean [us]
float32 ctrl_cycle_period_max_us        # control thread wake-to-wake period, max [us]
uint32  ctrl_cycle_overrun_count        # cycles with duration > target, per window

#===============================================================================
# Reference command chain
#===============================================================================
# Freshness of the targets sent down by the upper (ROS 2) controller.
float32 ctrl_reference_update_ratio      # share of cycles in the window that received a new target (0.0-1.0)
float32 ctrl_reference_age_mean_us       # target age, mean [us]
float32 ctrl_reference_age_max_us        # target age, max [us]
float32 ctrl_reference_interarrival_max_us  # interval between target arrivals, max [us]

#===============================================================================
# Lumped-disturbance residual (measurement only)
#===============================================================================
# Per-joint lumped disturbance torque estimate tau_ext [Nm], gravity-compensated. It lumps
# friction, model error and contact together — an estimate, not a force measurement.
#
# The array has one entry per joint, or is empty when ctrl_disturbance_residual_cycles is 0.
float32[] ctrl_disturbance_residual_max_nm  # raw signed peak: the value with the largest |.| in the window [Nm]
uint32 ctrl_disturbance_residual_cycles     # cycles in the window where the residual was measured;
                                            # 0 = not measured in this window

#===============================================================================
# EtherCAT bus — bus cycle health
#===============================================================================
float32 bus_cycle_duration_max_us    # bus cycle duration, max [us]
float32 bus_cycle_duration_mean_us   # bus cycle duration, mean [us]
float32 bus_cycle_period_error_max_us  # bus period error, max [us] (actual - target)
uint32  bus_cycle_overrun_count      # bus cycle overruns (duration > period), per window
uint32  ecat_wkc_mismatch_count      # working counter mismatches, per window

# Phase-lock / distributed clock (DC) observability.
uint32  bus_torque_zoh_count         # torque hand-off ZOH count, per window (the previous
                                     # torque was reused because no new command was ready)
uint32  ecat_dc_drift_max_ns         # DC sync monitor drift, max [ns], per window
                                     # (max over the valid samples; per-cycle error samples
                                     # are skipped). 0 = DC not wired/disabled, or a real
                                     # max drift of 0 — the value alone cannot tell them apart.
                                     # 4294967295 (UINT32_MAX) = DC enabled but the monitor
                                     # unavailable (errors for the whole window — never a silent 0)
