#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check a replay window, or compare outputs of multiple matching windows.

    python3 -B tools/verify.py results/c0 results/c8

Only files in the result directories are read. A no-map run is recognized by
the absence of save_local_pcd in its recorded command. TF equality is checked
by the live recorder; the archived result contains its verdict and TF count.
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


def settings(folder, run, m):
    n, mode, env, cmd = run['x'], run['a'], run['env'], run['cmd']
    require(n in range(1, 5) and mode in ('auto', 'sweep', *map(str, range(9))), 'core settings')
    require(all(run[k] == m[k] for k in ('x', 'a', 'continuous')), 'run/metrics configuration')
    mask = set(range(n))
    require(cmd[:3] == ['taskset', '-c', ','.join(map(str, range(n)))] and
            'local_rate:=100.0' in cmd, 'mapper taskset or rate')
    cap = int(mode) if mode.isdigit() else 8
    expected = dict(OMP_NUM_THREADS=str(n), OPENBLAS_NUM_THREADS='1', OMP_WAIT_POLICY='PASSIVE',
                    K3_A100_CORES=str(cap), K3_FRONT_CORES=mode, K3_A100_STAGES=m['stages'],
                    K3_A100_IDLE_MS='0', K3_TRACE='1')
    for key, value in expected.items():
        require(env.get(key) == value, f'unexpected {key}')
    libs = (folder / 'loaded.txt').read_text(encoding='utf-8').splitlines()
    require(any('odometry_node' in p for p in libs) and
            not any('libgtsam' in p or 'libk3_vgicp' in p for p in libs), 'odometry binary or unexpected backend')
    if cap:
        for library in ('libk3_pool', 'libspert'):
            require(any(library in p for p in libs), f'missing {library}')
    return mask, cap


def threads(folder, m, mask):
    """Mirror replay.sample, including idle SpeRT threads on unused cores."""
    first, last, a100, seen = {}, {}, {}, set()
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
        require(cpu in cpus and (cpus <= mask or cpus <= set(range(8, 16))), f'TID {tid}: CPU affinity')
        if t == 0:
            first[tid] = ns
        last[tid] = ns
        if cpu >= 8:
            a100.setdefault(tid, set()).add(cpu)
    require(wall > 0 and first, 'empty thread window')
    same(wall, m['elapsed_s'], 'elapsed_s')
    # psutil process accounting includes short-lived tasks missed by sampling.
    # The per-thread host sum is diagnostic, not an exact substitute.
    delta = {tid: (ns - first.get(tid, 0)) for tid, ns in last.items()}
    ai = sum(delta[tid] for tid in a100) * 1e-9
    sampled_host = sum(ns for tid, ns in delta.items() if tid not in a100) * 1e-9
    if 'cpu_start_s' in m or 'cpu_end_s' in m:
        require(0 <= m['cpu_start_s'] <= m['cpu_end_s'], 'process counter endpoints')
        same(m['cpu_end_s'] - m['cpu_start_s'], m['cpu_s'], 'cpu_s')
    host = m['cpu_s'] - ai
    require(0 < host <= wall * len(mask) + 0.05 and sampled_host > 0, 'X100 CPU budget')
    same(ai, m['ai_s'], 'ai_s')
    same(host, m['x100_s'], 'x100_s')
    same(host / wall, m['mean_x100'], 'mean_x100')
    return {tid: cpus for tid, cpus in a100.items() if delta[tid] > 0}, sampled_host


def pool(log, m, cap, tasks):
    if not cap:
        require(not tasks and m['ai_s'] == 0 and not re.search(r'K3_(FRONT|POOL|WORK|SWEEP) ', log),
                'A100 activity in CPU baseline')
        return {}
    requested, calls, points, fallback = map(int, one(log, r'K3_FRONT cap=(\d+) calls=(\d+) points=(\d+) fallback=(\d+)'))
    limit, peak, grants, expired, idle = map(int, one(log,
        r'K3_GRANTS limit=(\d+) peak=(\d+) grants=(\d+) expired=(\d+) idle_ms=(\d+)'))
    require(requested == cap and 0 < peak == grants <= limit <= cap and fallback == expired == idle == 0,
            'pool limits, grants or fallback')
    enabled = set(m['stages'].split(','))
    workers = {}
    for name, cpu, tid, blocks, ns in re.findall(
            r'K3_WORK stage=(\w+) cpu=(\d+) tid=(\d+) blocks=(\d+) cpu_ns=(\d+)', log):
        cpu, tid, blocks, ns = map(int, (cpu, tid, blocks, ns))
        stage = workers.setdefault(name, {})
        require(cpu in tasks.get(tid, set()) and cpu not in stage and blocks > 0 and ns > 0,
                f'{name}: missing, duplicate or inactive A100 worker {tid} on {cpu}')
        stage[cpu] = blocks
    hist = {}
    for name, count, blocks, shrunk, widths in re.findall(
            r'K3_POOL stage=(\w+) calls=(\d+) blocks=(\d+) shrunk=(\d+) widths=([\d,]+)', log):
        count, blocks, shrunk = map(int, (count, blocks, shrunk))
        bins = list(map(int, widths.split(',')))
        stage = workers.get(name, {})
        require(name not in hist and (enabled == {'all'} or name in enabled), f'{name}: unexpected stage')
        require(len(bins) == 8 and sum(bins) == count > 0 and shrunk <= count and
                not any(bins[min(peak, len(stage)):]) and sum(stage.values()) == blocks and
                sum(i * n for i, n in enumerate(bins, 1)) <= blocks, f'{name}: widths or block counts')
        if name == 'match':
            hybrid = re.findall(r'K3_HYBRID host_match_blocks=(\d+)', log)
            total = blocks + (int(hybrid[0]) if hybrid else 0)
            require(count == calls and 64 * (total - calls) < points <= 64 * total, 'match workload')
        hist[name] = bins
    require(hist and hist.keys() == workers.keys() and log.count('K3_POOL ') == len(hist)
            and log.count('K3_WORK ') == sum(map(len, workers.values())), 'pool/worker record mismatch')
    require(('match' in hist) == (calls > 0) == (points > 0), 'front counters')
    if ('match' in enabled or enabled == {'all'}) and m['poses'] > 1:
        require(calls > 0, 'matching requested but inactive')
    if m['a'] == 'sweep':
        sweep = re.findall(r'K3_SWEEP call=(\d+) target=(\d+) points=(\d+) wall_ns=(\d+)', log)
        require(len(sweep) == calls and sum(int(r[2]) for r in sweep) == points, 'sweep totals')
        for i, (seq, target, size, ns) in enumerate(sweep):
            require(int(seq) == i and int(target) == 1 + (i * 5 + i // 8) % 8 and int(size) > 0 and int(ns) > 0,
                    f'sweep call {i}')
    return hist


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
    warmup = m.get('warmup', 11)
    require(0 <= warmup < n and n - warmup == m['poses'] == m['tf'] == len(poses) == len(latencies)
            == int(one(log, r'Odometry totals: poses=(\d+)')), 'pose, TF or latency count mismatch')
    ends, delays = [], []
    previous_tx = 0
    for i, (pose, row) in enumerate(zip(poses, latencies), warmup):
        seq, start, end, rx, tx = map(int, row[:5])
        require(seq == i and (start, rx) == scans[i] and 80_000_000 <= end - start <= 120_000_000
                and rx <= tx and previous_tx < tx and (not ends or ends[-1] < end), f'scan/pose pairing {i}')
        require(all(map(math.isfinite, pose)) and abs(math.hypot(*pose[4:]) - 1) < 1e-5, f'pose {i}')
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
    # CPU-only builds omit trace lines. If present, verify the entire window.
    if 'K3_FRAME ' in log:
        frames = re.findall(r'K3_FRAME synced=(\d+)[^\n]*? end_ns=(\d+)', log)
        require([(int(i), int(t)) for i, t in frames] == list(enumerate(ends, warmup + 1)),
                'mapper timestamps or dropped frames')
    return tuple(t for t, _ in scans), tuple(ends)


def verify(folder, maps=None):
    m = json.loads((folder / 'metrics.json').read_text(encoding='utf-8'))
    run = json.loads((folder / 'run.json').read_text(encoding='utf-8'))
    log = (folder / 'mapping.log').read_text(encoding='utf-8', errors='replace')
    mask, cap = settings(folder, run, m)
    stamps = trajectory(folder, log, run, m)
    require(m['valid'] is True, 'recorder rejected this run, including live TF checks')
    tasks, sampled = threads(folder, m, mask)
    widths = pool(log, m, cap, tasks)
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
    summary = dict(directory=str(folder), x=m['x'], a=m['a'], scans=m['lidar'], poses=m['poses'],
                   ai_s=m['ai_s'], x100_s=m['x100_s'], sampled_x100_s=sampled, p95_ms=m['p95_ms'],
                   p99_ms=m['p99_ms'], widths=widths, odom_sha=odo, map_sha=map_sha)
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
