#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
p=${INSTALL_DIR:-$root/install}
d=${1:?choose an unused test results directory}
mkdir "$d"
c++ -std=c++17 -O2 "$root/runtime/contention.cpp" -I"$p/include" -L"$p/lib" -Wl,-rpath,"$p/lib" -lk3_pool -pthread -o "$d/contention"
export K3_A100_CORES=8
for idle in 0 400; do
  K3_A100_IDLE_MS=$idle timeout 8s "$d/contention" owner >"$d/owner$idle.log" 2>&1 &
  owner=$!
  for i in {1..150}; do
    if grep -q 'width=8 ' "$d/owner$idle.log"; then break; fi
    sleep .01
  done
  grep -q 'width=8 ' "$d/owner$idle.log"
  K3_A100_IDLE_MS=0 timeout 8s "$d/contention" client >"$d/client$idle.log" 2>&1
  wait "$owner"
  cat "$d/owner$idle.log" "$d/client$idle.log"
done
grep -q 'owner retained=8' "$d/owner0.log"
grep -q 'owner retained=0' "$d/owner400.log"
