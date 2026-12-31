#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check a replay window, or compare outputs of multiple matching windows.

    python3 -B tools/verify.py results/cpu4 results/cpu8

Only files in the result directories are read. A no-map run is recognized by
the absence of save_local_pcd in its recorded command. Check the mapper's
loaded binaries, CPU affinity and recorded TF against the odometry stream.
"""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import sys


def require(condition, message):
    if not condition:
        raise ValueError(message)


def same(actual, expected, label):
    require(math.isfinite(actual) and math.isfinite(expected) and
            math.isclose(actual, expected, rel_tol=1e-10, abs_tol=1e-9),
            f'{label}: computed {actual}, recorded {expected}')


def rows(path, header):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.reader(stream)
        fields = header.split()
        require(next(reader, []) == fields, f'{path.name}: header')
        for line, row in enumerate(reader, 2):
            require(len(row) == len(fields), f'{path.name}:{line}: columns')
            yield row


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1048576), b''):
            h.update(chunk)
    return h.hexdigest()


def one(log, pattern):
    hits = re.findall(pattern, log)
    require(len(hits) == 1, f'expected one {pattern.split(":")[0]} record')
    return hits[0]


def check_libraries(paths):
    names = {Path(p).name.lower() for p in paths}
    require('odometry_node' in names, 'odometry executable missing')
    blocked = ('libk3_pool', 'libspert', 'libspinekernel', 'libgtsam', 'libk3_vgicp')
    unexpected = sorted(name for name in names if name.startswith(blocked))
    require(not unexpected, f'unexpected runtime or backend: {unexpected}')


def settings(folder, run, m):
    n, env, cmd = run['x'], run['env'], run['cmd']
    cpus = run['cpus']
    require(n > 0 and len(cpus) == n and cpus == sorted(set(cpus)) and min(cpus) >= 0, 'mapper CPU list')
    require(run['a'] == m['a'] == '0' and m['ai_s'] == 0, 'CPU-only settings')
    require(all(run[k] == m[k] for k in ('x', 'continuous')), 'run/metrics configuration')
    require(cmd[:3] == ['taskset', '-c', ','.join(map(str, cpus))] and
            'local_rate:=100.0' in cmd, 'mapper taskset or rate')
    expected = dict(OMP_NUM_THREADS=str(n), OPENBLAS_NUM_THREADS='1', OMP_WAIT_POLICY='PASSIVE',
                    K3_TRACE='1')
    for key, value in expected.items():
        require(env.get(key) == value, f'unexpected {key}')
    check_libraries((folder / 'loaded.txt').read_text(encoding='utf-8').splitlines())
    return set(cpus)


def threads(folder, m, mask):
    """Check all sampled mapper threads, including idle workers."""
    first, last, seen = {}, {}, set()
    wall = -1
    for t, tid, allowed, cpu, ns in rows(folder / 'threads.csv', 'wall_s tid allowed last_cpu sched_ns'):
        t, tid, cpu, ns = float(t), int(tid), int(cpu), int(ns)
        cpus = set(map(int, allowed.split()))
        require(math.isfinite(t) and t >= wall and (wall >= 0 or t == 0), 'snapshot order')
        if t != wall:
            wall = t
            seen.clear()
        require(tid > 0 and tid not in seen and ns >= last.get(tid, 0), f'TID {tid}: counter or duplicate')
        seen.add(tid)
        require(cpu in cpus and cpus <= mask, f'TID {tid}: CPU affinity')
        if t == 0:
            first[tid] = ns
        last[tid] = ns
    require(wall > 0 and first, 'empty thread window')
    same(wall, m['elapsed_s'], 'elapsed_s')
    # Process accounting also covers short-lived tasks that escape sampling.
    sampled = sum(ns - first.get(tid, 0) for tid, ns in last.items()) * 1e-9
    require(0 <= m['cpu_start_s'] <= m['cpu_end_s'], 'process counter endpoints')
    same(m['cpu_end_s'] - m['cpu_start_s'], m['cpu_s'], 'cpu_s')
    host = m['cpu_s']
    require(0 < host <= wall * len(mask) + 0.05 and sampled > 0, 'CPU budget')
    same(host / wall, m['mean_cpu_cores'], 'mean_cpu_cores')
    same(host, m['x100_s'], 'x100_s')
    same(host / wall, m['mean_x100'], 'mean_x100')
    return sampled


def seconds(t):
    sec, ns = divmod(t, 10**9)
    return sec + ns * 1e-9


def trajectory(folder, log, run, m):
    scans = [tuple(map(int, row)) for row in rows(folder / 'scans.csv', 'lidar_stamp_ns lidar_monotonic_ns')]
    n = len(scans)
    totals = list(map(int, one(log, r'Input totals: lidar=(\d+) imu=(\d+) synced=(\d+) pending_scans=(\d+)')))
    require(n == m['lidar'] and n > 0 and m['imu'] > 0 and run['frames'] in (0, n)
            and totals == m['received'] == [n, m['imu'], n, 0], 'lost input, pending scans or wrong window')
    require('queue full' not in log and m['queue_errors'] == 0, 'input queue overflow')
    require(all(u < v and a < b for (u, a), (v, b) in zip(scans, scans[1:])), 'scan order')
    poses = [tuple(map(float, row)) for row in rows(folder / 'slam_odom.csv', 't x y z qx qy qz qw')]
    latencies = list(rows(folder / 'latency.csv', 'scan_index lidar_stamp_ns scan_end_ns lidar_monotonic_ns '
                          'odom_monotonic_ns scan_duration_ms latency_ms'))
    tfs = list(rows(folder / 'tf.csv', 'stamp_ns x y z qx qy qz qw'))
    warmup = 11
    require(warmup < n and n - warmup == m['poses'] == m['tf'] == len(tfs) == len(poses) == len(latencies)
            == int(one(log, r'Odometry totals: poses=(\d+)')), 'pose, TF or latency count mismatch')
    ends, delays = [], []
    previous_tx = 0
    for i, (pose, tf, row) in enumerate(zip(poses, tfs, latencies), warmup):
        seq, start, end, rx, tx = map(int, row[:5])
        require(seq == i and (start, rx) == scans[i] and 80_000_000 <= end - start <= 120_000_000
                and rx <= tx and previous_tx < tx and (not ends or ends[-1] < end), f'scan/pose pairing {i}')
        require(all(map(math.isfinite, pose)) and abs(math.hypot(*pose[4:]) - 1) < 1e-5, f'pose {i}')
        require(int(tf[0]) == end and tuple(map(float, tf[1:])) == pose[1:], f'TF mismatch at scan {i}')
        same(seconds(end) - seconds(scans[0][0]), pose[0], f'pose {i} time')
        same((end - start) / 1e6, float(row[5]), f'scan {i} duration')
        same((tx - rx) / 1e6, float(row[6]), f'scan {i} latency')
        ends.append(end)
        delays.append((tx - rx) / 1e6)
        previous_tx = tx
    delays.sort()
    for q in (50, 95, 99, 100):
        key = f'p{q}_ms'
        same(delays[math.ceil(len(delays) * q / 100) - 1], m[key], key)
    frames = re.findall(r'K3_FRAME synced=(\d+)[^\n]*? end_ns=(\d+)', log)
    require([(int(i), int(t)) for i, t in frames] == list(enumerate(ends, warmup + 1)),
            'mapper timestamps or dropped frames')
    return tuple(t for t, _ in scans), tuple(ends)


def verify(folder, maps=None):
    m = json.loads((folder / 'metrics.json').read_text(encoding='utf-8'))
    run = json.loads((folder / 'run.json').read_text(encoding='utf-8'))
    log = (folder / 'mapping.log').read_text(encoding='utf-8', errors='replace')
    mask = settings(folder, run, m)
    stamps = trajectory(folder, log, run, m)
    require(m['valid'] is True, 'recorder rejected this run, including live TF checks')
    sampled = threads(folder, m, mask)
    require(not re.search(r'K3_(FRONT|POOL|WORK|SWEEP|SPINE) ', log), 'unexpected accelerator activity')
    odo = digest(folder / 'slam_odom.csv')
    require(odo == m['odom_sha'], 'trajectory digest mismatch')
    save = any(t.startswith('save_local_pcd:=') for t in run['cmd'])
    cloud = folder / 'local.pcd'
    if save and maps is not None and not cloud.exists():
        key = (folder / 'local.pcd.sha256').read_text().strip()
        require(re.fullmatch('[a-f0-9]{64}', key) and key == m['map_sha'], 'invalid archived map index')
        cloud = maps / (key + '.pcd')
    require(save == cloud.is_file(), 'expected map missing or unexpected local.pcd')
    map_sha = digest(cloud) if save else None
    require(m['map_sha'] == map_sha and (not save or cloud.stat().st_size > 0), 'map digest mismatch')
    # Compare bag identity and timestamps, not host submission times or CPU budgets.
    identity = (run['bag'], m['imu'], stamps)
    summary = dict(directory=str(folder), x=m['x'], scans=m['lidar'], poses=m['poses'],
                   x100_s=m['x100_s'], sampled_x100_s=sampled, p95_ms=m['p95_ms'],
                   p99_ms=m['p99_ms'], odom_sha=odo, map_sha=map_sha)
    return identity, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', type=Path, nargs='+')
    args = parser.parse_args()
    ref_input = ref_odom = ref_map = None
    for folder in args.directories:
        try:
            identity, result = verify(folder)
            if ref_input is None:
                ref_input, ref_odom = identity, result['odom_sha']
            require(identity == ref_input, 'different recording or sensor window')
            require(result['odom_sha'] == ref_odom, 'different trajectory')
            if result['map_sha'] is not None:
                if ref_map is None:
                    ref_map = result['map_sha']
                require(result['map_sha'] == ref_map, 'different local map')
            print('PASS', json.dumps(result, sort_keys=True, allow_nan=False))
        except (OSError, ValueError, KeyError, TypeError, IndexError, csv.Error) as exc:
            print(f'FAIL {folder}: {exc}', file=sys.stderr)
            return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
