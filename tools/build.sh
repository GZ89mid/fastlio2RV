#!/usr/bin/env bash
set -eo pipefail
p=$(cd "$(dirname "$0")"/.. && pwd)
source /opt/ros/humble/setup.bash
work=${BUILD_DIR:-"$p/build"}
dest=${INSTALL_DIR:-"$p/install"}
opts="-O2 -DNDEBUG"
if [[ $(uname -m) == riscv64 ]]; then opts+=" -march=rv64gc -mabi=lp64d -fno-tree-vectorize -fno-tree-slp-vectorize"; fi
cmake -G Ninja -S "$p" -B "$work" -DCMAKE_INSTALL_PREFIX="$dest" \
  -DFASTLIO_SPINE_ROOT="${FASTLIO_SPINE_ROOT:-}" \
  -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS_RELEASE=$opts" \
  -DFASTLIO_K3_FRONT="${FASTLIO_K3_FRONT:-ON}" -DFASTLIO_WITH_LIVOX="${FASTLIO_WITH_LIVOX:-OFF}" -DBUILD_TESTING=ON
cmake --build "$work" --parallel "${JOBS:-4}"
ctest --test-dir "$work" --output-on-failure
cmake --install "$work"
ldd "$dest/lib/fastlio2rv/odometry_node" | grep -E 'lib(k3_pool|spert|pcl_common)|not found'
sha256sum "$dest/lib/fastlio2rv/odometry_node"
