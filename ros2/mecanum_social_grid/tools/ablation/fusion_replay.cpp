// Runs the robot's own SensorFusion on events from stdin, without ROS. Text protocol, see fusion.py.
#include <iomanip>
#include <iostream>
#include <string>
#include "dynamuhsim_perception/sensor_fusion.hpp"

using namespace dynamuhsim_perception;

int main()
{
  std::ios::sync_with_stdio(false);
  SensorFusion fusion;  // the defaults equal dynamic_perception.yaml, fusion.py checks that
  std::cout << std::setprecision(17);
  std::string kind;
  while (std::cin >> kind) {
    double stamp;
    std::size_t n;
    std::vector<FusedObjectState> state;
    if (kind == "RESET") {
      fusion.reset();
      fusion = SensorFusion();
      continue;
    }
    std::cin >> stamp;
    if (kind == "L") {
      std::cin >> n;
      std::vector<LidarTrackObservation> rows(n);
      for (auto & o : rows) {
        int tracking, motion;
        std::cin >> o.lidar_id >> tracking >> motion >> o.x >> o.y >> o.vx >> o.vy >> o.radius >> o.confidence;
        for (auto & c : o.covariance) {std::cin >> c;}
        std::cin >> o.age >> o.hits >> o.missed;
        o.tracking_state = static_cast<TrackingState>(tracking);
        o.motion_state = static_cast<MotionState>(motion);
      }
      state = fusion.ingest_lidar(rows, stamp);
    } else if (kind == "C") {
      bool has_fov;
      CameraFov2D fov;
      std::cin >> has_fov >> fov.x >> fov.y >> fov.yaw >> fov.horizontal_fov_rad >> n;
      fov.min_range_m = fusion.config().camera_min_depth_m;
      fov.max_range_m = fusion.config().camera_max_depth_m;
      std::vector<CameraHumanObservation> rows(n);
      for (auto & d : rows) {
        std::cin >> d.class_id >> d.class_name >> d.confidence >> d.x >> d.y >> d.depth_m >> d.valid_depth_samples >>
          d.has_odom_pose;
      }
      state = fusion.ingest_camera(rows, stamp, has_fov ? std::optional<CameraFov2D>(fov) : std::nullopt);
    } else {
      return 2;
    }
    if (!std::cin) {return 3;}
    std::cout << state.size() << '\n';
    for (const auto & o : state) {
      std::cout << o.id << ' ' << int(o.class_id) << ' ' << int(o.tracking_state) << ' ' << int(o.motion_state) << ' '
                << int(o.source_mask) << ' ' << o.x << ' ' << o.y << ' ' << o.vx << ' ' << o.vy << ' ' << o.radius << ' '
                << o.confidence << ' ' << o.semantic_confidence;
      for (double c : o.covariance) {std::cout << ' ' << c;}
      std::cout << ' ' << o.has_lidar_stamp << ' ' << o.last_lidar_stamp_s << ' ' << o.has_camera_stamp << ' '
                << o.last_camera_stamp_s << '\n';
    }
  }
}
