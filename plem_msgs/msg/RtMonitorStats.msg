# RtMonitorStats.msg - RT monitoring system health statistics
#
# This message provides meta-information about the RT monitoring system itself,
# including queue fill levels, publisher lag, and data loss statistics.
# Published periodically for system health monitoring.

# Header with ROS time
std_msgs/Header header

# Queue status (fill percentage 0.0-100.0)
float32 rt_queue_fill_pct           # RT data queue fill percentage
float32 event_queue_fill_pct        # Event queue fill percentage — the fullest of the per-producer-thread Event queues

# Publisher latency
float32 publisher_lag_ms            # Lag between RT sample and publish time

# Drop statistics - cumulative totals
uint64 rt_overflow_total            # Total RT samples lost to queue overflow
uint64 event_overflow_total         # Total events lost to queue overflow, summed over the per-producer-thread Event queues

# Drop statistics - delta since last message
uint64 rt_overflow_delta            # RT overflow count since last stats message

# Sequence continuity check
uint64 seq_gap_count_delta          # Sequence gaps detected since last message

# Configuration info
uint32 cycle_period_us              # Configured RT cycle period in microseconds
