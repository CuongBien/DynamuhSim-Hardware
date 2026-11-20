# Git Diff Summary — E02.2–E02.3

## 1. Files Modified for E02.2–E02.3

| File | Summary of Changes |
|---|---|
| `ros2/dynamuhsim_description/config/dimensions.yaml` | Updated Prototype V0.1 chassis (`0.255 x 0.150 x 0.210 m`, `ground_clearance: 0.050 m`), outer envelope metadata (`0.255 x 0.220 m`), wheels (`r=0.031`, `w=0.025`, `half_length=0.055`, `half_width=0.090`), and level-3 LiDAR (`x=0.060`, `y=0.000`, `z_from_floor=0.240`, provisional `roll/pitch=0.0`, `yaw=pi`). Preserved uncalibrated `camera` and `imu` entries. |
| `ros2/dynamuhsim_description/urdf/dynamuhsim.urdf.xacro` | Replaced single solid chassis `<visual>` with 3 deck plates (`0.050, 0.130, 0.210 m`) and 4 corner standoffs (`standoff_r=0.0015 m` for `3 mm` diameter), documented provisional visual approximations and collision vs navigation footprint, kept all frame/joint names and `z_from_floor - wheel_r`. |
| `ros2/dynamuhsim_lidar/launch/ydlidar_x3.launch.py` | Preserved `use_static_tf` argument; derived standalone fallback `base_link -> laser_frame` static TF dynamically from `dynamuhsim_description/config/dimensions.yaml` (`[0.060, 0.0, 0.209]`, `[0, 0, 1, 0]`) instead of obsolete `[0, 0, 0.02]` identity transform. |
| `ros2/dynamuhsim_lidar/rviz/ydlidar_x3.rviz` | Changed standalone LiDAR RViz preset `Fixed Frame` from `base_link` to `laser_frame`. |

## 2. Evidence Files Added

- `docs/e02_2_e02_3/e02_2_robot_description_update.md`
- `docs/e02_2_e02_3/e02_3_tf_validation.md`
- `docs/e02_2_e02_3/validation_results.json`
- `docs/e02_2_e02_3/git_diff_summary.md`
- `docs/e02_2_e02_3/frames_2026-11-20_22.06.26.gv`
- `docs/e02_2_e02_3/frames_2026-11-20_22.06.26.pdf`

## 3. Preserved Unrelated Working-Tree Changes

Kept untouched (outside E02.2–E02.3 scope):
- `ros2/dynamuhsim_lidar/config/x3.yaml` (`fixed_resolution: false` from E01.4A)
- `ros2/dynamuhsim_lidar/launch/e01_4a.launch.py`
- `ros2/dynamuhsim_lidar/rviz/e01_4a.rviz`
- `ros2/dynamuhsim_navigation/` (already uses `0.255 x 0.220 m` footprint)

## 4. Rollback Instructions

To revert only the E02.2–E02.3 modified tracked files without touching `x3.yaml` or untracked packages:
```bash
git -C ~/DynamuhSim-Hardware checkout -- \
  ros2/dynamuhsim_description/config/dimensions.yaml \
  ros2/dynamuhsim_description/urdf/dynamuhsim.urdf.xacro \
  ros2/dynamuhsim_lidar/launch/ydlidar_x3.launch.py \
  ros2/dynamuhsim_lidar/rviz/ydlidar_x3.rviz
```
And remove the evidence directory if desired:
```bash
rm -rf ~/DynamuhSim-Hardware/docs/e02_2_e02_3
```
