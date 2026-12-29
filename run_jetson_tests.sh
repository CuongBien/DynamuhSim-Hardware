#!/usr/bin/env bash
# Every test of this checkout on the Jetson. No motor, no velocity topic, no ESP32: people and sensors are fake or recorded.
#   ./run_jetson_tests.sh            everything, with 10 minutes of continuous running
#   ./run_jetson_tests.sh --quick    under 2 minutes
#   ./run_jetson_tests.sh --only merge,graph
# Build first with setup_social.sh, with the same DYNAMUHSIM_WS and DYNAMUHSIM_SOCIAL_VENV.
set -o pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export DYNAMUHSIM_WS="${DYNAMUHSIM_WS:-$HOME/dynamuhsim_ros2_ws}"
export DYNAMUHSIM_SOCIAL_VENV="${DYNAMUHSIM_SOCIAL_VENV:-$HOME/.local/share/dynamuhsim/stgcnn-venv}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
bag="${DYNAMUHSIM_TEST_BAG:-$HOME/bags/school_corridor_roundtrip}" bag_start="${DYNAMUHSIM_TEST_BAG_START:-185}"
mode=full only=
while (($#)); do
    case "$1" in
        --quick) mode=quick ;;
        --full) mode=full ;;
        --only) only=",${2:?--only needs names},"; shift ;;
        *) sed -n '2,6s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 2 ;;
    esac
    shift
done
py="$DYNAMUHSIM_SOCIAL_VENV/bin/python" test="$root/ros2/mecanum_social_grid/test" build="$DYNAMUHSIM_WS/build"
grid="$build/mecanum_social_grid"
[[ -x "$py" && -f "$DYNAMUHSIM_WS/install/setup.bash" ]] || { echo "Run setup_social.sh first: $py or $DYNAMUHSIM_WS is missing." >&2; exit 2; }
((ROS_DOMAIN_ID > 0)) || { echo 'Domain 0 belongs to the robot. Choose another ROS_DOMAIN_ID.' >&2; exit 2; }
# Tests take GPU time and memory from a driving robot.
if running="$(pgrep -af 'controller_server|bt_navigator|navigation\.launch\.py|start_web_nav' | grep -v pgrep)"; then
    echo "Navigation is running, nothing was started:" >&2; echo "$running" >&2; exit 2
fi
export PATH="/usr/bin:/bin:$PATH"
source "$DYNAMUHSIM_WS/install/setup.bash"
logs="${DYNAMUHSIM_LOG_DIR:-$HOME/.local/state/dynamuhsim/logs}/jetson-tests-$(date +%Y%m%d-%H%M%S)-$mode"
mkdir -p "$logs"
report() { printf '%-4s  %-18s %5s  %s\n' "$@" | tee -a "$logs/summary.txt"; }
wanted() { [[ -z "$only" || "$only" == *",$1,"* ]]; }

# check NAME SECONDS COMMAND...    exit code 0 is a pass, a skipped case inside is shown and never counted as one
check() {
    local name="$1" limit="$2" began=$SECONDS code note=
    shift 2
    wanted "$name" || return 0
    printf '\n$ %s\n' "$*" >"$logs/$name.log"
    timeout --foreground -k 20 "$limit" "$@" >>"$logs/$name.log" 2>&1
    code=$?
    if ((code == 0)); then
        report PASS "$name" "$((SECONDS - began))s" "$(grep -E '^Ran [0-9]+ tests|tests passed|^[0-9]+ passed' "$logs/$name.log" | paste -sd ' ' | cut -c1-90)"
    else
        ((code != 124 && code != 137)) || note="no end after $limit s. "
        report FAIL "$name" "$((SECONDS - began))s" "${note}$logs/$name.log"
        tail -n 12 "$logs/$name.log" | sed 's/^/      /'
    fi
    while read -r note; do skip "$name" "$note"; done < <(grep -oP "(?<= \.\.\. skipped ).*" "$logs/$name.log")
}
skip() { wanted "$1" || return 0; report SKIP "$1" - "$2"; }
full() { [[ "$mode" == full || -n "$only" ]]; }

{
    echo "$(date '+%F %T')  $mode  commit $(git -C "$root" rev-parse --short HEAD) $(git -C "$root" branch --show-current), $(git -C "$root" status --porcelain | wc -l) uncommitted files"
    echo "workspace $DYNAMUHSIM_WS  venv $DYNAMUHSIM_SOCIAL_VENV  domain $ROS_DOMAIN_ID  power $(nvpmodel -q 2>/dev/null | head -1)"
} | tee "$logs/summary.txt"

# 1. Environment
check environment 60 "$py" "$test/check_environment.py" -v
check native 20 /usr/bin/python3 "$root/ros2/dynamuhsim_navigation/scripts/check_native_runtime.py" --workspace "$DYNAMUHSIM_WS" --backend tensorrt
# 2. Tests that came with the packages. forecast also holds the tests of the four fixes and of V4+.
for package in mecanum_social_grid dynamuhsim_perception dynamuhsim_navigation; do
    check "ctest-${package#*_}" 120 ctest --test-dir "$build/$package" --output-on-failure --no-tests=error
done
# Only tests without real time run at the same time as another one.
check launch 120 /usr/bin/python3 "$test/check_launch.py" -v &
check forecast-gpu 300 env DYNAMUHSIM_TEST_BACKEND=tensorrt "$py" "$test/check_forecast.py" -v
wait
check movers 60 "$py" "$test/check_movers.py" -v
check backend 120 "$py" "$test/check_backend.py" -v
if full; then
    check imm 300 "$py" "$test/check_imm.py" -v &
    check forecast-cpu 300 env DYNAMUHSIM_TEST_BACKEND=cpu "$py" "$test/check_forecast.py" -v
    wait
    check navigation-py 300 "$py" -m pytest -q -p no:cacheprovider "$root/ros2/dynamuhsim_navigation/tests"
    check gpu 300 "$py" "$test/check_gpu.py"
fi
# 5. Every profile with 0 to 15 people, NaN and lost messages
check profiles 300 env DYNAMUHSIM_TEST_BACKEND=tensorrt "$py" "$test/check_profiles.py" -v &
# 3. Each branch against the merge, and 4. false yields, with the real MPPI
if full; then
    wait
    check build-probes 1200 cmake --build "$grid" --target optimizer_probe social_loop -- -j1
    check merge 900 "$py" "$test/check_merge.py" --models --critic "$DYNAMUHSIM_WS"
    check ablation 900 "$py" "$test/check_ablation.py" -v MetricTests ManifestTests ResumeTests ThorMagniTests ReplayTests PipelineTests
    check ablation-live 600 "$py" "$test/check_ablation.py" -v LiveTests
    domain=70
    for profile in full52 cv8 tutr imm full52_robust tutr_robust; do  # two at a time, like the closed loop
        domain=$((domain + 1))
        check "yield-$profile" 300 env ROS_DOMAIN_ID="$domain" "$py" "$test/check_optimizer.py" "$grid/optimizer_probe" "$profile" &
        ((domain % 2)) || wait
    done
    # 6. Closed loop, the command of docs/SOCIAL_V4.md
    check closed-loop 600 env ROS_DOMAIN_ID=112 "$py" "$test/check_social_loop.py" "$grid/social_loop" --modes v3,v4,gst --seed 21
else
    check merge 120 "$py" "$test/check_merge.py"
    wait
fi
# 7. The launched nodes on fake sensors
if full; then
    check graph 300 "$py" "$test/check_ros_graph.py" --seconds 15 --profiles gst,dual,near_far,full52,tutr,imm,cv8,full52_robust,tutr_robust
    if [[ -d "$bag" ]]; then
        check camera-bag 300 "$py" "$test/check_rgbd_ros.py" --bag "$bag" --start "$bag_start"
    else
        skip camera-bag "no recorded camera at $bag, set DYNAMUHSIM_TEST_BAG"
    fi
    # The node in real time on detections like those of the D435i, then behind the fusion
    check live-camera 60 env ROS_DOMAIN_ID=77 "$py" "$test/check_live_node.py" --backend tensorrt --source yolo_rgbd
    check live-fused 60 env ROS_DOMAIN_ID=77 "$py" "$test/check_live_node.py" --backend tensorrt --source fused
    # 8. Continuous running
    check endurance 800 "$py" "$test/check_ros_graph.py" --seconds 600 --profiles gst
else
    check graph 60 "$py" "$test/check_ros_graph.py" --seconds 8 --profiles gst
fi
skip live-sensors "needs the camera, the LiDAR and a person in front of the robot"
skip motors "needs the ESP32 and lifted wheels. These tests never drive"

count() { grep -c "^$1" "$logs/summary.txt"; }
failed="$(count FAIL)"
printf '\n%s passed, %s failed, %s skipped in %s s. Logs: %s\n' "$(count PASS)" "$failed" "$(count SKIP)" "$SECONDS" "$logs" | tee -a "$logs/summary.txt"
((failed == 0))
