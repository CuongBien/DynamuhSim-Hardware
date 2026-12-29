# Effective path in odom: Full52, held in place, or constant velocity for a new fused person.
# Index 0 is the observation, indices 1..12 are spaced by 100 ms.
uint64 id
float32[13] x
float32[13] y
float32 vx
float32 vy
bool turning
# V4 (social_profile dual), empty otherwise. Both checkpoints joined and calibrated:
# mean position and covariance of this person every 100 ms, 49 samples = 0..4.8 s.
float32[<=49] mean_x
float32[<=49] mean_y
float32[<=49] cov_xx
float32[<=49] cov_xy
float32[<=49] cov_yy
bool standing
# social_profile jmid, empty otherwise. K joint scenarios: positions every 0.4 s, 0..4.8 s, row-major [scenario][time].
# Scenario k of everybody in one grid belongs together: mixing scenarios of different people shows gaps nobody foresaw.
float32[<=416] scenario_x
float32[<=416] scenario_y
