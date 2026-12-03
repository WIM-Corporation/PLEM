# Robot operating mode (/{robot_id}/status_broadcaster/robot_mode). The mode changes when a transition is
# commanded; the brakes and controllers follow it, so a mode does not say that they have finished.
int8 BRAKED=0      # brake engagement is commanded
int8 STOPPING=1    # decelerating out of TRAJECTORY before a mode change; transient, not a SetMode target
int8 TRAJECTORY=2  # motion mode: the trajectory or stream controller commands the joints
int8 FREEDRIVE=3   # motion mode for hand guiding: the freedrive controller commands the joints
int8 ERROR=-1      # reserved; not published
int8 mode
