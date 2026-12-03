# ControllerTelemetryBatch.msg
# A batch of K telemetry samples (full control-cycle rate, undecimated at the source;
# e.g. 25 msg/s at 1 kHz / K=40 — message rate scales with the configured cycle_time.
# Delivery is BestEffort: undecimated production, not a guaranteed-lossless transport).
# Batches are internally contiguous: the producer flushes early at an emission gap
# (skipped cycles, e.g. P-STOP) or on idle, so batch_size may be < K.
# `values` is flat batch_size x signal_slots, SAMPLE-MAJOR:
#   sample0=[sig0..sigN-1], sample1=[sig0..sigN-1], ...
# signal_slots = sum(signal.count) from the manifest; index join via ControllerManifest.
std_msgs/Header          header
builtin_interfaces/Time  start_stamp   # monotonic-derived time of this batch's first sample
uint32                   period_ns     # nominal sample interval = configured RT period (e.g. 1000000 @1 kHz, 200000 @5 kHz)
uint16                   batch_size    # number of samples in this message (<= K; partial on gap/idle flush)
uint16                   signal_slots  # = sum(signal.count); must match the manifest
float64[]                values        # batch_size * signal_slots, sample-major
