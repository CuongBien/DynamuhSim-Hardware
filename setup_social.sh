#!/usr/bin/env bash
# E09 RGB-D (YOLO26n) + TUTR social grid for Nav2 MPPI.
# Build the same overlay used by start_web_nav.sh. Never start a robot or a ROS graph here.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ws="${DYNAMUHSIM_WS:-$HOME/dynamuhsim_ros2_ws}"
venv="${DYNAMUHSIM_SOCIAL_VENV:-$HOME/.local/share/dynamuhsim/social-venv}"
engine="${YOLO_ENGINE_PATH:-$HOME/.dynamuhsim/models/yolo26n_fp16.engine}"
pkg="$root/ros2/mecanum_social_grid"

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "Run in the robot's ROS 2 Jazzy environment (/opt/ros/jazzy)." >&2
    exit 1
fi
export PATH="/usr/bin:/bin:$PATH" PYTHONDONTWRITEBYTECODE=1
source /opt/ros/jazzy/setup.bash
if [[ ! -x "$venv/bin/python" ]]; then
    env -u PYTHONPATH /usr/bin/python3 -m venv "$venv" || {
        echo "Install python3-venv on the Jazzy host and retry." >&2
        exit 1
    }
fi
env -u PYTHONPATH "$venv/bin/python" -m pip --disable-pip-version-check install \
    --only-binary=:all: -r "$pkg/model/requirements.txt"
export DYNAMUHSIM_SOCIAL_VENV="$venv"
mkdir -p "$ws"
cd "$ws"
# dynamuhsim_perception (human_detector_node) links TensorRT and CUDA from JetPack.
# Limit compilation parallelism on Orin Nano, including colcon's Makefile backend.
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-1}"
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
colcon build --base-paths "$root/ros2" --symlink-install --executor sequential \
    --packages-up-to dynamuhsim_navigation dynamuhsim_perception mecanum_social_grid \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=ON
source install/local_setup.bash
ctest --test-dir build/mecanum_social_grid --output-on-failure --no-tests=error
"$venv/bin/python" "$pkg/test/check_forecast.py"
/usr/bin/python3 "$pkg/test/check_launch.py"
ros2 run mecanum_social_grid social_tutr --self-test
if [[ ! -s "$engine" ]]; then
    echo "WARNING: YOLO26n TensorRT engine not found at $engine" >&2
    echo "Build it once on this Jetson (needs yolo26n.onnx):" >&2
    echo "  bash $root/ros2/dynamuhsim_perception/scripts/build_yolo_trt_engine.sh /path/to/yolo26n.onnx $engine" >&2
fi
echo "Ready. Source $ws/install/setup.bash for standalone ROS commands."
