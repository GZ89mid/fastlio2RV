#!/usr/bin/env bash
# Measurements run serially. Numeric 0 uses the exact same binary with A100 disabled.
set -eo pipefail
p=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-96} ROS_LOCALHOST_ONLY=1
root=${RESULTS_DIR:-$p/results}
bag=${C01:?Set C01 to the directory containing c01_new_0.db3}
exe=${NPU_BIN:-$p/install/lib/fastlio2npu/odometry_node}
prefix=${1:?Supply an unused run prefix}
suite=${2:-pair}
[[ "$prefix" =~ ^[A-Za-z0-9_-]+$ ]] || exit 2
run(){
    local key=$1 x=$2 a=$3 stages=$4
    shift 4
    local d="$root/${prefix}_$key"
    echo "$(date -Is) $d x=$x a=$a stages=$stages"
    taskset -c "${PLAYER_CPU:-6}" python3 -B "$p/tools/replay.py" "$bag" "$d" \
      --exe "$exe" --a "$a" --x "$x" --stages "$stages" "$@"
}
case "$suite" in
  pair)
    run c8 2 8 all
    run c0 2 0 all
    ;;
  widths)
    for a in 8 1 7 2 6 3 5 4 0 auto; do
      run "w$a" 2 "$a" all --frames "${N_FRAMES:-120}"
    done
    ;;
  x100)
    for x in 1 4 2 3; do run "xa$x" "$x" auto all --frames "${N_FRAMES:-0}"; done
    for x in 3 2 4 1; do run "xb$x" "$x" auto all --frames "${N_FRAMES:-0}"; done
    ;;
  stages)
    for s in match match,jacobian match,deskew match,voxel match,rebuild match,insert,rebuild all; do
      run "${s//,/_}" 2 8 "$s" --frames "${N_FRAMES:-120}"
    done
    ;;
  motion)
    run continuous 2 8 all --continuous
    bag=${MID:?Set MID to the directory containing the MID360 recording}
    run mid0 2 0 all
    run mid8 2 8 all
    ;;
  *) echo "Suites: pair widths x100 stages motion" >&2; exit 2 ;;
esac
