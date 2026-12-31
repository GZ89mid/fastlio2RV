#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# K3 PointCloud2 preset. Run from any directory. Never changes the caller's shell.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
tools="$root/tools"
build="$root/build-cpu"
prefix="$root/install-cpu"
exe="$prefix/lib/fastlio2rv/odometry_node"
fail() { echo "fastlio2RV: $*" >&2; exit 1; }
usage() {
  echo "Usage: bash tools/k3.sh build | run [c01|mid360_bag] [ROS arguments...] | replay BAG_DIR NEW_RESULT_DIR [--align-gravity true|false]" >&2
  exit 2
}

case "${1:-}" in
  build)
    [[ $# == 1 ]] || usage
    export BUILD_DIR="$build" INSTALL_DIR="$prefix" FASTLIO_WITH_LIVOX=OFF
    export FASTLIO_TUNE_K3=ON
    bash "$tools/build.sh"
    (cd "$prefix" && sha256sum lib/fastlio2rv/odometry_node > k3.sha256)
    exit 0
    ;;
  run)
    profile=${2:-c01}
    [[ "$profile" == c01 || "$profile" == mid360_bag ]] || usage
    ;;
  replay)
    [[ -d "$2" && ! -e "$3" ]] || usage
    [[ $# == 3 || ( $# == 5 && "$4" == --align-gravity && ( "$5" == true || "$5" == false ) ) ]] || usage
    ;;
  *) usage ;;
esac

[[ -x "$exe" && -f "$prefix/k3.sha256" ]] || fail 'Run bash tools/k3.sh build first'
(cd "$prefix" && sha256sum -c --quiet k3.sha256) || fail 'Rebuild the K3 preset'
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
source "$prefix/share/fastlio2rv/local_setup.bash"
xcores=${K3_X100_CORES:-4}
[[ "$xcores" =~ ^[1-8]$ ]] || fail 'K3_X100_CORES must be 1..8'
export K3_SHARED_ROWS=1
export K3_RT_INPUT=1 K3_RT_MATCH=1 K3_RT_POSE=1 K3_RT_TREE=1 K3_TREE_LIMIT=256
export OMP_NUM_THREADS="$xcores" OMP_DYNAMIC=FALSE OMP_WAIT_POLICY=PASSIVE OPENBLAS_NUM_THREADS=1
export K3_POSE_DELAY_MS=${K3_POSE_DELAY_MS:-75}
[[ "$K3_POSE_DELAY_MS" =~ ^[1-9][0-9]?$ ]] || fail 'K3_POSE_DELAY_MS must be 1..99'

if [[ "$1" == run ]]; then
  # Preserve the live DDS domain and network settings. The replay-only
  # shared memory transport would hide publishers on other machines.
  exec taskset -c "0-$((xcores-1))" "$exe" --ros-args --params-file "$root/config/mapping.yaml" \
    --params-file "$root/config/$profile.yaml" -p local_rate:=100.0 "${@:3}"
fi

export FASTRTPS_DEFAULT_PROFILES_FILE="$tools/local_shm.xml"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-96} ROS_LOCALHOST_ONLY=0
taskset -c 0-7 python3 -B "$tools/replay.py" "$2" "$3" --exe "$exe" \
  --player-cpu 6 --x "$xcores" --continuous "${@:4}"
python3 -B "$tools/verify.py" "$3"
python3 -B "$tools/cadence.py" "$3" --strict
