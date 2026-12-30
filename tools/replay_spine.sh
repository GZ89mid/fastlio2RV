#!/usr/bin/env bash
# Run from the K3 workspace. Results always go to a new directory.
set -eo pipefail
rv=$(cd "$(dirname "$0")/.." && pwd)
cd "${K:-$HOME/k3_slam}"
prefix=${1:?new result prefix}
frames=${2:?frame count (0 for full replay)}
shift 2
[[ $prefix =~ ^[a-zA-Z0-9_]+$ && $frames =~ ^[0-9]+$ && $# -gt 0 ]] || exit 2
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source "$rv/install/share/fastlio2rv/local_setup.bash"
export FASTRTPS_DEFAULT_PROFILES_FILE="$rv/tools/local_shm.xml"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-96} ROS_LOCALHOST_ONLY=0
export K3_RT_INPUT=1 K3_RT_MATCH=1 K3_RT_POSE=1 K3_RT_TREE=1 K3_TREE_LIMIT=256
export K3_SHARED_ROWS=1 K3_POSE_DELAY_MS=65 K3_MATCH_HYBRID=1 K3_MATCH_HOSTS=3
unset K3_RT_SEARCH
sha256sum "$rv/install/lib/fastlio2rv/odometry_node" "$rv/install/lib/libk3_pool.so"
ref=
i=0
for mode in "$@"; do
  case "$mode" in off|host|pool) ;; *) exit 2 ;; esac
  i=$((i+1))
  target="results/${prefix}_${i}_${mode}"
  test ! -e "$target"
  export K3_SPINE_FILTER="$mode"
  date -Is
  echo "$target"
  taskset -c 6 python3 -B "$rv/tools/replay.py" ws/src/fastlio/rosbag/c01_new "$target" \
    --frames "$frames" --x 4 --a 8 --continuous --stages match,deskew,jacobian,classify,gain
  python3 -B "$rv/tools/cadence.py" "$target"
  python3 -B "$rv/tools/verify.py" ${ref:+"$ref"} "$target"
  if [[ $mode != off ]]; then
    grep -E 'K3_SPINE .*compact=[1-9]' "$target/mapping.log"
  fi
  if [[ $mode == pool ]]; then grep 'K3_POOL stage=gain' "$target/mapping.log"; fi
  ref=${ref:-$target}
done
