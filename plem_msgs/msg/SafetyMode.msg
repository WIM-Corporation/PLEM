# Safety state (/{robot_id}/status_broadcaster/safety_mode). It takes priority over RobotMode.
int8 NORMAL=0           # no safety restriction on the mode
int8 PROTECTIVE_STOP=1  # a protective stop or a hardware fault is active; TRAJECTORY is refused until it clears
int8 safety_mode
