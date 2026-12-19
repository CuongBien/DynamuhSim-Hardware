# stamp = observation time, coordinates in local_costmap.global_frame.
# 13 axis-aligned slices at +0.0, +0.1, ..., +1.2 s.
# Row-major [time][y][x], origin at the lower left corner of cell (0,0).
# Decode soft cost = data[i] * cost_scale / 100. Masks always use scale 1.
# Zero does not certify free space.
std_msgs/Header header
float64 origin_x
float64 origin_y
float32 resolution
uint32 width
uint32 height
float32 cost_scale 1.0
uint8[] data
