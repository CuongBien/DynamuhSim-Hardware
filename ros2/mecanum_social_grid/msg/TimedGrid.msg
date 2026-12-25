# stamp = observation time, coordinates in local_costmap.global_frame.
# 13 axis-aligned slices. Slice k is at header.stamp + k * step_ns.
# Full52: 100 ms (1.2 s). Dual: 200 ms (2.4 s). ETH: 400 ms (4.8 s).
# Row-major [time][y][x], origin at the lower left corner of cell (0,0).
# Decode soft cost = data[i] * cost_scale / 100. Masks always use scale 1.
# Zero does not certify free space.
std_msgs/Header header
uint32 step_ns 100000000
float64 origin_x
float64 origin_y
float32 resolution
uint32 width
uint32 height
float32 cost_scale 1.0
uint8[] data
# Synchronized V3/V4 input. Empty for grid-only mode. New people appear once their velocity is reliable.
TrackForecast[<=12] forecasts
