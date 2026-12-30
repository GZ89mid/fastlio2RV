#!/usr/bin/env bash
# Requires a K3 build with FASTLIO_SPINE_ROOT, plus ROS/PCL-free Eigen headers.
set -euo pipefail
cd "$(dirname "$0")/.."
build=${BUILD_DIR:-"$PWD/build"}
out=${1:?new directory for paired raw results}
mkdir "$out"
flags=(-O2 -std=c++17 -DNDEBUG -march=rv64gc -mabi=lp64d -fno-tree-vectorize -fno-tree-slp-vectorize)
g++ "${flags[@]}" -Iinclude -I/usr/include/eigen3 -fopenmp tests/spine_bench.cpp \
    "$build/libfastlio2rv_core.a" -L"$build/runtime" -Wl,-rpath,"$build/runtime" -lk3_pool -o "$out/spine_bench"
export K3_FRONT_CORES=8 K3_A100_CORES=8 K3_A100_STAGES=gain K3_A100_IDLE_MS=0
export OMP_NUM_THREADS=4 OMP_WAIT_POLICY=PASSIVE OPENBLAS_NUM_THREADS=1
for mode in host pool; do
    K3_SPINE_FILTER=$mode taskset -c 0-3 "$out/spine_bench" >"$out/$mode.csv" 2>"$out/$mode.log"
    cat "$out/$mode.log"
done
grep -q 'K3_POOL stage=gain' "$out/pool.log"
python3 - "$out" <<'PY'
from pathlib import Path
import csv,statistics,sys
for f in sorted(Path(sys.argv[1]).glob('*.csv')):
    rows=list(csv.DictReader(f.open()))
    for n in sorted({int(r['rows']) for r in rows}):
        group=[r for r in rows if int(r['rows'])==n]
        assert len(group)==16
        a,b=[statistics.median(int(r[k])/int(r['reps'])/1000 for r in group)
             for k in ['baseline_ns','compact_ns']]
        print(f'{f.stem:4s} {n:4d} rows {a:9.3f} -> {b:9.3f} us {a/b:.3f}x')
PY
