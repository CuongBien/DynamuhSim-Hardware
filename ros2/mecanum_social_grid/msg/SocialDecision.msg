# Diagnostic from MPPI. No actuator consumes this message.
std_msgs/Header header
builtin_interfaces/Time observation_stamp
string action
uint64 track_id
# model (see social_profile in /social/tracks), velocity (straight line) or none.
string hypothesis
# Nominal route. -1 means no threshold crossing / no valid measurement.
float32 ttc_s
float32 tcpa_s
float32 dcpa_m
float32 target_speed_mps
float32 lateral_offset_m
float32 grid_age_s
float32 weighted_spread
# V4 only, -1 otherwise. Chance that the person enters the personal zone if the robot
# keeps going, and that they pass on the robot's left. The robot takes the other side.
float32 conflict_probability -1.0
float32 person_left_probability -1.0
