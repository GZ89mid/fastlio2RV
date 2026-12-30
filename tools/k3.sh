#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# K3 PointCloud2 preset. Run from any directory. Never changes the caller's shell.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
tools="$root/tools"
build="$root/build-k3"
prefix="$root/install-k3"
exe="$prefix/lib/fastlio2rv/odometry_node"
fail() { echo "fastlio2RV: $*" >&2; exit 1; }
usage() {
  echo "Usage: bash tools/k3.sh build | run [c01|mid360_bag] [ROS arguments...] | replay BAG_DIR NEW_RESULT_DIR [--align-gravity true|false]" >&2
  exit 2
}

case "${1:-}" in
  build)
    [[ $# == 1 ]] || usage
    # This patch adds only new files. Extract into the isolated build tree;
    # neither a network checkout nor a modified system SpineKernel is needed.
    patchfile="$tools/spine-fp64.patch"
    sum=$(sha256sum "$patchfile" | cut -d' ' -f1)
    spine="$build/fp64-$sum"
    if [[ ! -d "$spine" ]]; then
      mkdir -p "$build"
      temp=$(mktemp -d "$build/fp64.XXXXXXXX")
      patch --batch --fuzz=0 -d "$temp" -p1 < "$patchfile"
      mv -T "$temp" "$spine"
    fi
    export BUILD_DIR="$build" INSTALL_DIR="$prefix" FASTLIO_SPINE_ROOT="$spine"
    export FASTLIO_K3_FRONT=ON FASTLIO_WITH_LIVOX=OFF
    bash "$tools/build.sh"
    grep -qx 'FASTLIO_PARALLEL_MATCH:BOOL=ON' "$build/CMakeCache.txt" || fail 'Parallel matching is disabled'
    (cd "$prefix" && sha256sum lib/fastlio2rv/odometry_node lib/libk3_pool.so > k3.sha256)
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
source /opt/ros/humble/setup.bash
source "$prefix/share/fastlio2rv/local_setup.bash"
export K3_A100_CORES=8 K3_FRONT_CORES=8 K3_A100_IDLE_MS=0
export K3_A100_STAGES=match,deskew,jacobian,classify,gain
export K3_SPINE_FILTER=pool K3_SHARED_ROWS=1
export K3_RT_INPUT=1 K3_RT_MATCH=1 K3_RT_POSE=1 K3_RT_TREE=1 K3_TREE_LIMIT=256
export K3_MATCH_HYBRID=1 K3_MATCH_HOSTS=3
export OMP_NUM_THREADS=4 OMP_WAIT_POLICY=PASSIVE OPENBLAS_NUM_THREADS=1
export K3_POSE_DELAY_MS=${K3_POSE_DELAY_MS:-55}
[[ "$K3_POSE_DELAY_MS" =~ ^[1-9][0-9]?$ ]] || fail 'K3_POSE_DELAY_MS must be 1..99'
unset K3_RT_SEARCH

if [[ "$1" == run ]]; then
  # Preserve the live DDS domain and network settings. The replay-only
  # shared memory transport would hide publishers on other machines.
  exec taskset -c 0-3 "$exe" --ros-args --params-file "$root/config/mapping.yaml" \
    --params-file "$root/config/$profile.yaml" -p local_rate:=100.0 "${@:3}"
fi

export FASTRTPS_DEFAULT_PROFILES_FILE="$tools/local_shm.xml"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-96} ROS_LOCALHOST_ONLY=0
taskset -c 6 python3 -B "$tools/replay.py" "$2" "$3" --exe "$exe" \
  --x 4 --a 8 --continuous --stages "$K3_A100_STAGES" "${@:4}"
python3 -B "$tools/verify.py" "$3"
grep -E 'K3_SPINE .*compact=[1-9][0-9]* dispatched=[1-9]' "$3/mapping.log" || fail 'No FP64 gain dispatch'
grep -F 'K3_POOL stage=gain ' "$3/mapping.log" || fail 'No A100 gain workers'
python3 -B "$tools/cadence.py" "$3" --strict
