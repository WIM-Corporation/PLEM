# Jog engine node status (/{robot_id}/jog/status): the session, the last engine step and the last ignored input.
# Published every engine step (100 Hz) while a session is admitting commands, and once on every other change.
std_msgs/Header header

uint8 IDLE=0     # no session: the motion lease is free
uint8 ARMING=1   # lease taken, waiting for the stream lane
uint8 ARMED=2    # commands are admitted — moving, or resting after a release (the next command is taken with no arm)
uint8 STOPPED=3  # an abnormal stop ended the motion; only a new arm resumes it
uint8 state 0

uint64 generation 0  # bumps on every admitted arm

uint8 KIND_NONE=0   # no command since the arm
uint8 KIND_TWIST=1
uint8 KIND_JOINT=2
uint8 KIND_POSE=3
uint8 command_kind 0  # the kind the session is fixed to; other kinds are ignored

uint8 OUTCOME_NONE=0
uint8 OUTCOME_TARGET=1   # a target went to the stream controller
uint8 OUTCOME_SKIPPED=2  # no target this step; the session stays
uint8 OUTCOME_STOP=3     # the session stopped
uint8 outcome 0
string reason ""  # skip or stop reason (e.g. BLOCKED, INPUT_STALE), the release that rested the session (ZERO_COMMAND,
                  # SPEED_ZERO — outcome NONE) or the refusal that left the session. Skips: BLOCKED (a joint limit or a
                  # collision pair named below holds it back), AT_TARGET (a pose at its target), DRIVE_LAG (waiting for
                  # the drive), DEADLINE, and "NO_STEP: <task error, QP outcome>" (no motion and no active constraint)

string[] limited_joints       # joints whose position limit holds them back this step
string[] proximity_links      # collision pairs that limit this step, one entry per pair in each array
string[] proximity_others
float64[] proximity_distances  # signed distance, m

string ignored_input ""  # why the latest dropped command was dropped; empty while none was
uint32 ignored_count 0  # commands dropped since the arm; 0 at every admitted arm

# The robot's move_group planning scene the engine keeps the arm away from (cell objects, attached objects, ACM).
uint8 SCENE_NOT_READY=0       # no full scene yet — arming is refused
uint8 SCENE_SYNCED=1
uint8 SCENE_RESYNCING=2       # the publisher changed; the last scene holds until the full one arrives
uint8 SCENE_LOST_KEEP_LAST=3  # move_group stopped publishing; jog goes on against the last scene
uint8 SCENE_DISABLED=4        # no move_group in this configuration: no scene
uint8 scene_sync 0

# near_singularity: true while a twist or pose command is close enough to a singularity that the engine slows
# the motion down. sigma_min: how close it is (smaller = closer). false and 0 otherwise and for a joint jog.
bool near_singularity false
float64 sigma_min 0.0
