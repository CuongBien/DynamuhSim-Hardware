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
# social_profile jmid_risk only, -1 or empty otherwise. Harm, 0 to 1, over the 20 joint scenarios: if the robot keeps going
# and with the chosen way. group: people walking or standing together are kept together.
float32 risk -1.0
float32 risk_after -1.0
bool group
# Seconds without progress, 0 while driving. escape: WAIT (somebody is about to leave), HOLD (nothing safe to do, Nav2's
# recovery takes over), or the way out being driven: GO, GO_LEFT, GO_RIGHT, SIDE_LEFT, SIDE_RIGHT, BACK.
# ASIDE is no deadlock: many people come at once and the robot stands at the side until they are through.
float32 stuck_s
string escape
