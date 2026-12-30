# Sourced by start_web_nav.sh (website), start_social_demo.sh (terminal), v4.sh, setup_social.sh and run_jetson_tests.sh.
# Website and terminal take the AI mode from here, so both drive with the same one. The forecast is the one word in
# social_profile.txt, the only file in which the checkouts of the methods differ. For one terminal:
# export DYNAMUHSIM_SOCIAL_PROFILE=near_far
SOCIAL_DEFAULT_PROFILE="${DYNAMUHSIM_SOCIAL_PROFILE:-$(<"$(dirname -- "${BASH_SOURCE[0]}")/ros2/dynamuhsim_navigation/config/social_profile.txt")}"
SOCIAL_DEFAULT_SOURCE=fused

# The checkout a workspace was built from. Empty if unknown.
workspace_checkout() {
  local cache="$1/build/mecanum_social_grid/CMakeCache.txt" home
  home="$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$cache" 2>/dev/null)" || true
  [[ -z "$home" ]] || realpath -m "$home/../.."
}

# Workspace for the scripts of the checkout $1: DYNAMUHSIM_WS, or the latest one built from this checkout. The scripts
# of one branch must never start the nodes of another branch.
robot_workspace() {
  local root ws from newest="" stamp=0 now unknown="" other=""
  root="$(realpath -m "$1")"
  if [[ -n "${DYNAMUHSIM_WS:-}" ]]; then
    from="$(workspace_checkout "$DYNAMUHSIM_WS")"
    if [[ -n "$from" && "$from" != "$root" ]]; then
      echo "$DYNAMUHSIM_WS was built from $from, but this script belongs to $root." >&2
      echo "Run the script in $from, or choose another DYNAMUHSIM_WS and run: bash $root/setup_social.sh" >&2
      return 1
    fi
    printf '%s' "$DYNAMUHSIM_WS"
    return 0
  fi
  for ws in "$HOME/dynamuhsim_ros2_ws" "$HOME/dynamuhsim_rooms_ws" "$HOME"/dynamuhsim_*_ws; do
    [[ -f "$ws/install/local_setup.bash" ]] || continue
    from="$(workspace_checkout "$ws")"
    if [[ "$from" == "$root" ]]; then
      now="$(stat -c %Y "$ws/build/mecanum_social_grid/colcon_build.rc" 2>/dev/null || echo 1)"
      if ((now > stamp)); then newest="$ws"; stamp="$now"; fi
    elif [[ -n "$from" ]]; then
      other="$ws"
    elif [[ -d "$ws/install/mecanum_social_grid" || -d "$ws/install/dynamuhsim_navigation" ]]; then
      # Built without a trace of its checkout. Prefer the first one that has the V3 planner.
      if [[ -z "$unknown" || ( ! -f "$unknown/install/mecanum_social_grid/share/mecanum_social_grid/msg/SocialDecision.msg" &&
            -f "$ws/install/mecanum_social_grid/share/mecanum_social_grid/msg/SocialDecision.msg" ) ]]; then unknown="$ws"; fi
    fi
  done
  if [[ -n "${newest:-$unknown}" ]]; then printf '%s' "${newest:-$unknown}"; return 0; fi
  echo "No built workspace for $root. Run: DYNAMUHSIM_WS=~/dynamuhsim_near_far_ws bash $root/setup_social.sh" >&2
  [[ -z "$other" ]] || echo "Workspaces such as $other belong to another branch and are not used." >&2
  return 1
}

# The same line for website and terminal, to compare them at a glance.
social_line() {
  local movers=false arg
  if [[ "$3" =~ ^(near_far|jmid|jmid_risk)$ && "$2" == fused ]]; then movers=true; fi
  for arg in "${@:5}"; do if [[ "$arg" == social_lidar_movers:=* ]]; then movers="${arg#*:=}"; fi; done
  if [[ "$1" == off ]]; then echo "AI: mode=off"; return; fi
  echo "AI: mode=$1 source=$2 profile=$3 planning=$4 lidar_outside_camera=$movers"
}

# Whether the Jetson may slow down while driving. Only reports: locking the clocks needs sudo and is up to the operator.
clock_line() {
  local low max
  low="$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_min_freq 2>/dev/null)" || return 0
  max="$(cat /sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq 2>/dev/null)" || return 0
  if [[ "$low" == "$max" ]]; then echo "clocks: locked at maximum"; else echo "clocks: not locked, see: bash jetson_realtime.sh status"; fi
}

# The website checkout that belongs to the hardware checkout $1: DynamuhSim-Website-x for DynamuhSim-Hardware-x if there is one.
website_checkout() {
  local site="$HOME/DynamuhSim-Website${1##*/DynamuhSim-Hardware}"
  if [[ -n "${DYNAMUHSIM_WEBSITE:-}" ]]; then site="$DYNAMUHSIM_WEBSITE"; elif [[ ! -d "$site" ]]; then site="$HOME/DynamuhSim-Website"; fi
  printf '%s' "$site"
}

# RViz on the Jetson's own screen, the one RustDesk shows, also when started over SSH.
use_jetson_screen() {
  local d
  [[ -z "${DISPLAY:-}" ]] || return 0
  for d in 0 1; do if [[ -S "/tmp/.X11-unix/X$d" ]]; then export DISPLAY=":$d"; break; fi; done
  if [[ -z "${XAUTHORITY:-}" && -f "/run/user/$(id -u)/gdm/Xauthority" ]]; then
    export XAUTHORITY="/run/user/$(id -u)/gdm/Xauthority"
  fi
}
