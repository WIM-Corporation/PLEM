uint8 MOVE_TYPE_MOVEJ=0
uint8 MOVE_TYPE_MOVEL=1
uint8 MOVE_TYPE_MOVEL_LIN=2
uint8 move_type 0

# Planner selection intent — what the caller needs, not which planner to use.
# The server resolves (motion_intent, move_type) to a pipeline via its fixed
# operation-to-planner map.
#
# DETERMINISTIC   — Industrial/predictable motion, no environmental collision
#                   avoidance required. Default.
# COLLISION_AWARE — Plan around environmental obstacles. Refused when no
#                   collision-aware planner is available (no fallback to
#                   DETERMINISTIC).
uint8 MOTION_INTENT_DETERMINISTIC=0
uint8 MOTION_INTENT_COLLISION_AWARE=1
uint8 motion_intent 0

# Diagnostic pipeline ASSERTION, not an override: the server still routes by
# (motion_intent, move_type); a non-empty hint that differs from the routed
# pipeline is REJECTED — it never re-routes the request.
# Accepted values match pipeline names registered with move_group
# (e.g. "pilz_industrial_motion_planner").
# Production callers should leave this empty.
string planner_hint ""

float64 speed_scale 0.2
float64 accel_scale 0.2
float64[] joints_rad
geometry_msgs/Pose target_pose
string frame_id "base_link"
string tcp_link_name "tcp"

# ─────────────────────────────────────────────────────────────────────────
# Planner tuning
# All fields below are optional; zero values mean "use server default".
# ─────────────────────────────────────────────────────────────────────────

# Planning time budget in seconds.
# 0.0 = use server default (typically 5.0 s).
float64 allowed_planning_time 0.0

# Number of planning attempts.
# 0 = use server default (typically 1).
int32 num_planning_attempts 0

# Escape hatch for callers that need the full expressive power
# of MoveIt path constraints. Standard path-level orientation constraints are
# represented as moveit_msgs/OrientationConstraint entries in
# raw_path_constraints.orientation_constraints. Leave default-constructed to
# disable path constraints.
moveit_msgs/Constraints raw_path_constraints
