#!/usr/bin/env bash
set -eo pipefail
p=$(cd "$(dirname "$0")"/.. && pwd)
if [[ -z "$AMENT_PREFIX_PATH" ]]; then
  source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
fi
work=${BUILD_DIR:-"$p/build"}
dest=${INSTALL_DIR:-"$p/install"}
cmake -G Ninja -S "$p" -B "$work" -DCMAKE_INSTALL_PREFIX="$dest" \
  -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG" \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DFASTLIO_PARALLEL_MATCH="${FASTLIO_PARALLEL_MATCH:-ON}" \
  -DFASTLIO_TUNE_K3="${FASTLIO_TUNE_K3:-OFF}" \
  -DFASTLIO_WITH_LIVOX="${FASTLIO_WITH_LIVOX:-OFF}" -DBUILD_TESTING=ON
cmake --build "$work" --parallel "${JOBS:-3}"
ctest --test-dir "$work" --output-on-failure
cmake --install "$work"
python3 -B "$p/tools/check_cpu.py" "$work" "$dest/lib/fastlio2rv/odometry_node"
sha256sum "$dest/lib/fastlio2rv/odometry_node"
