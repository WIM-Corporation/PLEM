std_msgs/Header header
float64 position  # width [m]
float64 effort    # force [N]; 0.0 when the driver does not report it
bool stalled
bool busy
bool grip_detected
bool reached_goal
bool has_error
bool connected     # false = the gripper stopped answering (cable, tool power); the fields above are the last reading
bool needs_initialization  # true = the device is not initialized and ignores position commands; false when the driver does not report it
bool object_dropped        # true = the device reported it lost the object it held, until the next gripper command; false when the driver does not report it
