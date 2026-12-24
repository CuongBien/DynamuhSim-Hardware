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
