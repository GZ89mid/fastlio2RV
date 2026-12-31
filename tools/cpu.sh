#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Same entry points for all supported Linux CPUs. Preserve the caller's cpuset.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
usage() {
  echo "Usage: bash tools/cpu.sh build | run [c01|mid360_bag] [ROS arguments...] | replay BAG_DIR NEW_RESULT_DIR [replay options...]" >&2
  exit 2
}
case "${1:-}" in
  build) [[ $# == 1 ]] || usage
         exec bash "$root/tools/build.sh" ;;
  run) profile=${2:-c01}
       [[ "$profile" == c01 || "$profile" == mid360_bag ]] || usage ;;
  replay) [[ -d "$2" && -n "$3" && ! -e "$3" ]] || usage ;;
  *) usage ;;
esac
if [[ -z "$AMENT_PREFIX_PATH" ]]; then source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"; fi
prefix=${INSTALL_DIR:-"$root/install"}
exe="$prefix/lib/fastlio2rv/odometry_node"
[[ -x "$exe" ]] || { echo "Run bash tools/cpu.sh build first" >&2; exit 1; }
source "$prefix/share/fastlio2rv/local_setup.bash"
export OMP_WAIT_POLICY=PASSIVE OPENBLAS_NUM_THREADS=1 OMP_DYNAMIC=FALSE
export K3_RT_INPUT=1 K3_RT_POSE=1 K3_RT_MATCH=1 K3_RT_TREE=1 K3_TREE_LIMIT=256 K3_SHARED_ROWS=1
if [[ "$1" == run ]]; then
  export OMP_NUM_THREADS=${OMP_NUM_THREADS:-$(python3 -c 'import os;print(min(4,len(os.sched_getaffinity(0))))')}
  exec "$exe" --ros-args --params-file "$root/config/mapping.yaml" \
    --params-file "$root/config/$profile.yaml" -p local_rate:=100.0 "${@:3}"
fi
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-96}
python3 -B "$root/tools/replay.py" "$2" "$3" --exe "$exe" --continuous "${@:4}"
python3 -B "$root/tools/verify.py" "$3"
python3 -B "$root/tools/cadence.py" "$3"
