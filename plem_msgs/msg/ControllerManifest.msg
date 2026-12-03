# ControllerManifest.msg
# The active controller's tunable params + telemetry signals, published latched
# (transient_local + reliable) at startup and republished about once a second. Names/types/ranges live here so the
# hot-path telemetry batch carries only values (a client joins them by index).
std_msgs/Header                  header
string                           controller_kind     # "adrc" | "pid" | "plugin:<id>"
bool                             tuning_locked       # true = the built-in gains are locked in this build: params[] is empty and the controller node declares no ROS parameters (get/set_parameters expose nothing). signals[] are unaffected. Plugins are never locked. Default false = unlocked.
ControllerParamDescriptor[]      params
ControllerSignalDescriptor[]     signals
