# Full52 observations and effective (including held) network path in odom.
# Index 0 is the observation, indices 1..12 are spaced by 100 ms.
uint64 id
float32[13] x
float32[13] y
float32 vx
float32 vy
bool turning
