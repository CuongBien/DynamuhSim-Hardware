#!/usr/bin/env bash
# Build the same overlay used by start_web_nav.sh. Never start a robot or a ROS graph here.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$root/social_env.sh"
ws="${DYNAMUHSIM_WS:-$(robot_workspace "$root" 2>/dev/null || true)}"
ws="${ws:-$HOME/dynamuhsim_ros2_ws}"
built_from="$(workspace_checkout "$ws")"
if [[ -n "$built_from" && "$built_from" != "$(realpath "$root")" ]]; then
    echo "$ws belongs to $built_from and is left alone. Give this checkout its own workspace:" >&2
    echo "  DYNAMUHSIM_WS=~/dynamuhsim_near_far_ws bash $root/setup_social.sh" >&2
    exit 1
fi
venv="${DYNAMUHSIM_SOCIAL_VENV:-$HOME/.local/share/dynamuhsim/stgcnn-venv}"
pkg="$root/ros2/mecanum_social_grid"
backend="${DYNAMUHSIM_SOCIAL_BACKEND:-tensorrt}"
log_dir="${DYNAMUHSIM_LOG_DIR:-$HOME/.local/state/dynamuhsim/logs}"
mkdir -p "$log_dir"
setup_log="$log_dir/setup-$(date +%Y%m%d-%H%M%S)-$$.log"
exec > >(tee -a "$setup_log") 2>&1
echo "Setup log: $setup_log"
/usr/bin/python3 "$root/ros2/dynamuhsim_navigation/scripts/record_resources.py" \
    --parent "$$" --log "${setup_log%.log}.memory.jsonl" &
[[ "$backend" == tensorrt || "$backend" == cpu ]] || { echo 'DYNAMUHSIM_SOCIAL_BACKEND must be tensorrt or cpu.' >&2; exit 1; }

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "Run in the robot's ROS 2 Jazzy environment (/opt/ros/jazzy)." >&2
    exit 1
fi
export PATH="/usr/bin:/bin:$PATH" PYTHONDONTWRITEBYTECODE=1
source /opt/ros/jazzy/setup.bash
# Re-running venv exposes JetPack's TensorRT bindings in existing CPU-only venvs,
# preserving the installed project dependencies.
env -u PYTHONPATH /usr/bin/python3 -m venv --system-site-packages "$venv" || {
    echo "Install python3-venv on the Jazzy host and retry." >&2
    exit 1
}
env -u PYTHONPATH "$venv/bin/python" -m pip --disable-pip-version-check install \
    --only-binary=:all: -r "$pkg/model/requirements.txt"
export DYNAMUHSIM_SOCIAL_VENV="$venv"
export DYNAMUHSIM_SOCIAL_BACKEND="$backend"
if [[ "$backend" == tensorrt ]]; then
    # Build outside navigation startup: tactic selection must not compete with Nav2.
    "$venv/bin/python" "$pkg/scripts/tensorrt_backend.py" --model "$pkg/model/stgcnn.onnx"
    "$venv/bin/python" "$pkg/scripts/tensorrt_backend.py" --model "$pkg/model/stgcnn_eth.onnx"
    "$venv/bin/python" "$pkg/scripts/tensorrt_backend.py" --model "$pkg/model/stgcnn_far.onnx"
    "$venv/bin/python" "$pkg/scripts/tensorrt_backend.py" --model "$pkg/model/jmid.onnx"
    "$venv/bin/python" "$pkg/scripts/tensorrt_backend.py" --model "$pkg/model/tutr.onnx"
    "$venv/bin/python" "$pkg/scripts/tensorrt_backend.py" --model "$pkg/model/stgcnn_robust.onnx"
    "$venv/bin/python" "$pkg/scripts/tensorrt_backend.py" --model "$pkg/model/tutr_robust.onnx"
    "$venv/bin/python" "$pkg/test/check_gpu.py"
fi
mkdir -p "$ws"
cd "$ws"
# The CPU-only reference can still build geometry/synthetic on hosts without JetPack.
build_options=()
if [[ "$backend" == cpu ]]; then
    build_options+=(--packages-ignore dynamuhsim_perception)
fi
# Limit compilation parallelism on Orin Nano, including colcon's Makefile backend.
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-1}"
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
colcon build --base-paths "$root/ros2" --symlink-install --executor sequential \
    --packages-up-to dynamuhsim_navigation "${build_options[@]}" \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=ON
source install/local_setup.bash
native_args=(--workspace "$ws" --backend "$backend" --durable)
if [[ "$backend" == cpu ]]; then native_args+=(--geometry); fi
/usr/bin/python3 "$root/ros2/dynamuhsim_navigation/scripts/check_native_runtime.py" "${native_args[@]}"
# Branch changes can leave a generated rosidl module referring to deleted message
# types. Importing the Python class alone does not exercise the native bindings.
check_rgbd_bindings() {
    "$venv/bin/python" -c 'from rclpy.type_support import check_is_valid_msg_type
from dynamuhsim_perception_msgs.msg import HumanDetectionArray
check_is_valid_msg_type(HumanDetectionArray)'
}
if ! check_rgbd_bindings; then
    echo "Regenerating stale RGB-D ROS message bindings..." >&2
    colcon build --base-paths "$root/ros2" --symlink-install --executor sequential \
        --packages-select dynamuhsim_perception_msgs --cmake-clean-first \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
    check_rgbd_bindings
fi
if [[ "$backend" == tensorrt ]]; then
    ctest --test-dir build/dynamuhsim_perception --output-on-failure --no-tests=error
    if [[ ! -s "$HOME/.dynamuhsim/models/yolo26n_fp16.engine" ]]; then
        echo "YOLO engine missing. Provide yolo_engine_path:=... or build it before the live RGB-D demo." >&2
    fi
fi
ctest --test-dir build/mecanum_social_grid --output-on-failure --no-tests=error
ctest --test-dir build/dynamuhsim_navigation --output-on-failure --no-tests=error
"$venv/bin/python" "$pkg/test/check_forecast.py"
if [[ "$backend" == tensorrt ]]; then
    DYNAMUHSIM_TEST_BACKEND=tensorrt "$venv/bin/python" "$pkg/test/check_forecast.py"
fi
"$venv/bin/python" "$pkg/test/check_backend.py"
"$venv/bin/python" "$pkg/test/check_imm.py"
/usr/bin/python3 "$pkg/test/check_launch.py"
ros2 run mecanum_social_grid social_stgcnn --self-test
ros2 run mecanum_social_grid social_stgcnn --self-test eth
ros2 run mecanum_social_grid social_stgcnn --self-test cv8
ros2 run mecanum_social_grid social_stgcnn --self-test tutr
ros2 run mecanum_social_grid social_stgcnn --self-test imm
ros2 run mecanum_social_grid social_stgcnn --self-test full52_robust
ros2 run mecanum_social_grid social_stgcnn --self-test tutr_robust
ros2 run mecanum_social_grid social_stgcnn --self-test dual
ros2 run mecanum_social_grid social_stgcnn --self-test near_far
ros2 run mecanum_social_grid social_stgcnn --self-test jmid
ros2 run mecanum_social_grid social_stgcnn --self-test jmid_risk
echo "Ready. Source $ws/install/setup.bash for standalone ROS commands."
