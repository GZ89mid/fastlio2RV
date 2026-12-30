#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Analyze fastlio2npu replay.py or K3 rt_fusion.py timing, offline.

    python3 -B tools/cadence.py RESULT_DIR [--strict] [--gap-tolerance-ms 5]

All durations are differences of integer CLOCK_MONOTONIC readings. Sensor
timestamps only identify scans. K3_FRAME published_ns records submission in
delayed mode, so K3_OUTPUT supplies the actual publication clock. The receiver
can run before publish() returns. Never clamp or add a presumed DDS delay.
The first 11 scans are initialization. The 5 ms departure tolerance is a
configurable soft acceptance criterion around 100 ms, not a hard RT guarantee.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import re

WARMUP = 11
PERIOD_NS = 100_000_000


def require(condition, msg):
    if not condition:
        raise ValueError(msg)


def rows(path):
    with path.open('r', encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def stats(samples):
    s = sorted(samples)
    if not s:
        return None
    require(s[0] >= 0, 'negative duration or out-of-order records')
    n = len(s)
    return dict(count=n, min=s[0]/1e6, mean=sum(s)/n/1e6, max=s[-1]/1e6,
                **{f'p{p}': s[math.ceil(n*p/100)-1]/1e6 for p in (50, 95, 99)},
                **{f'over_{threshold}ms': sum(v > threshold*10**6 for v in s)
                   for threshold in (100, 105, 110, 120, 150, 200)})


def cadence(times):
    gaps = [b-a for a, b in zip(times, times[1:])]
    data = stats(gaps)
    require(data and data['min'] > 0, 'missing, duplicate or nonmonotonic clock values')
    data['hz'] = (len(times)-1)*1e9/(times[-1]-times[0])
    data['within_95_105ms'] = sum(95_000_000 <= v <= 105_000_000 for v in gaps)
    data['within_90_110ms'] = sum(90_000_000 <= v <= 110_000_000 for v in gaps)
    return data


def jitter(times, reference=None):
    """Absolute change in successive gaps relative to 10 Hz or paired source gaps."""
    measured = [b-a for a, b in zip(times, times[1:])]
    source = ([b-a for a, b in zip(reference, reference[1:])]
              if reference is not None else [PERIOD_NS] * len(measured))
    require(len(measured) == len(source), 'unmatched cadence windows')
    return stats([abs(a-b) for a, b in zip(measured, source)])


def events(log):
    by = {'INPUT': 'end_ns', 'READY': 'end_ns', 'FRAME': 'end_ns', 'OUTPUT': 'synced'}
    groups = {key: {} for key in by}
    pattern = r'\bK3_(INPUT|READY|FRAME|OUTPUT)((?: [a-z_]+=-?\d+)+)'
    for tag, text in re.findall(pattern, log):
        values = {k: int(v) for k, v in re.findall(r'([a-z_]+)=(-?\d+)', text)}
        index = values[by[tag]]
        require(index not in groups[tag], f'duplicate K3_{tag} {by[tag]}={index}')
        groups[tag][index] = values
    return groups


def analyze(folder, gap_tolerance_ms=5.0):
    folder = Path(folder)
    require(math.isfinite(gap_tolerance_ms) and gap_tolerance_ms >= 0, 'invalid gap tolerance')
    run_path = folder/'run.json'
    run = json.loads(run_path.read_text(encoding='utf-8-sig')) if run_path.exists() else {}
    log = (folder/'mapping.log').read_text(encoding='utf-8', errors='replace')
    e = events(log)
    scans = [(int(r['lidar_stamp_ns']), int(r['lidar_monotonic_ns'])) for r in rows(folder/'scans.csv')]
    require(all(a < b and s < t for (a, s), (b, t) in zip(scans, scans[1:])), 'scan time order')
    require(run.get('frames') in (None, 0, len(scans)), 'truncated replay window')
    require(len(scans) >= WARMUP + 2, 'need at least two scans after initialization')
    require('queue full' not in log, 'input queue overflow')
    totals = re.findall(r'Input totals: lidar=(\d+) imu=\d+ synced=(\d+) pending_scans=(\d+)', log)
    if totals:
        require(totals == [(str(len(scans)), str(len(scans)), '0')], 'incomplete input totals')
    lat = rows(folder/'latency.csv')
    require(len(lat) == len(scans)-WARMUP == len(e['FRAME']), 'missing poses or frames after scan 11')
    require(len(e['INPUT']) == len(scans) and
            [v['lidars'] for v in e['INPUT'].values()] == list(range(1, len(scans)+1)),
            'missing or nonsequential K3_INPUT')
    fusion = 'global_odom_monotonic_ns' in lat[0]
    local = rows(folder/'latency_local.csv') if fusion else []
    require(not fusion or len(local) == len(lat), 'incomplete fusion local pose window')
    delay_env = run.get('env', {}).get('K3_POSE_DELAY_MS')
    delay = int(delay_env or 0) if delay_env is not None else None
    scheduled = bool(e['OUTPUT'])
    require(delay is None or (0 <= delay < 100 and bool(delay) == scheduled),
            'K3_OUTPUT and K3_POSE_DELAY_MS disagree')
    expected = list(range(WARMUP+1, len(scans)+1))
    require([v['synced'] for v in e['FRAME'].values()] == expected, 'K3_FRAME sequence mismatch')
    require(not scheduled or list(e['OUTPUT']) == expected, 'K3_OUTPUT sequence mismatch')
    send, submitted, published, receive, local_rx = [], [], [], [], []
    headers, pending, queued_times = [], [], []
    conversion, queue, ready, dispatch, mapping, tail, callback = [], [], [], [], [], [], []
    output_hold, target_late, wakeup_late = [], [], []

    def delivery(row, index, header, stamp, start, column):
        pair = tuple(int(row[k]) for k in ('scan_index', 'lidar_stamp_ns', 'scan_end_ns', 'lidar_monotonic_ns'))
        require(pair == (index, header, stamp, start), f'mismatched scan {index}')
        rx = int(row[column])
        require(rx >= start and math.isclose(float(row['latency_ms']), (rx-start)/1e6, abs_tol=1e-8),
                f'invalid {column} or latency at scan {index}')
        return rx

    for k, r in enumerate(lat):
        index = int(r['scan_index'])
        stamp = int(r['scan_end_ns'])
        require(index == k+WARMUP, f'expected scan index {k+WARMUP}, got {index}')
        header, start = scans[index]
        require(header < stamp, f'nonpositive scan duration at scan {index}')
        headers.append(header)
        send.append(start)
        receive.append(delivery(r, index, header, stamp, start,
                                'global_odom_monotonic_ns' if fusion else 'odom_monotonic_ns'))
        if fusion:
            local_rx.append(delivery(local[k], index, header, stamp, start, 'slam_odom_monotonic_ns'))
        require(stamp in e['FRAME'] and stamp in e['INPUT'], f'unmatched end_ns at scan {index}')
        f = e['FRAME'][stamp]
        seq = f['synced']
        require(seq == index + 1 == e['INPUT'][stamp]['lidars'], f'unmatched sequence at scan {index}')
        queued = e['INPUT'][stamp]['queued_ns']
        queued_times.append(queued)
        pending.append(e['INPUT'][stamp]['pending'])
        require(pending[-1] >= 0, 'negative input queue size')
        begin, mapped, submit, done = (f[key+'_ns'] for key in ('begin', 'mapped', 'published', 'done'))
        require(start <= queued <= begin <= mapped <= submit <= done, f'invalid frame clocks at scan {index}')
        conversion.append(queued-start)
        queue.append(begin-queued)
        if stamp in e['READY']:
            at = e['READY'][stamp]['ready_ns']
            require(queued <= at <= begin, f'invalid K3_READY for scan {index}')
            ready.append(at-queued)
            dispatch.append(begin-at)
        mapping.append(mapped-begin)
        tail.append(done-submit)
        callback.append(done-begin)
        submitted.append(submit)
        pub = submit
        if scheduled:
            o = e['OUTPUT'][seq]
            at, target, pub = (o[key+'_ns'] for key in ('ready', 'target', 'published'))
            require(mapped <= at <= pub and pub >= target, f'invalid output clocks at scan {index}')
            output_hold.append(max(target-at, 0))
            target_late.append(pub-target)
            wakeup_late.append(max(at-target, 0))
        published.append(pub)

    def latency(times):
        return stats([t-start for start, t in zip(send, times)])

    local_times = local_rx if fusion else receive
    depths = sorted(pending)
    summary = dict(directory=str(folder), fusion=fusion, continuous=run.get('continuous'),
                   complete=True, sequence_consistent=True, warmup_scans=WARMUP,
                   scans=len(scans), inputs=len(e['INPUT']), poses=len(lat), first_scan_index=WARMUP,
                   delay_ms=delay, publication_clock='K3_OUTPUT' if scheduled else 'K3_FRAME',
                   slots=len(wakeup_late), missed_slots=sum(v > 0 for v in wakeup_late),
                   pending=dict(count=len(depths), max=depths[-1], over_one=sum(v > 1 for v in depths),
                                **{f'p{p}': depths[math.ceil(len(depths)*p/100)-1] for p in (50,95,99)}),
                   queue_errors=0, peak_pending=depths[-1],
                   header_gap_ms=cadence(headers), queue_input_gap_ms=cadence(queued_times),
                   send_gap_ms=cadence(send), submit_gap_ms=cadence(submitted),
                   publish_gap_ms=cadence(published), receive_gap_ms=cadence(receive),
                   local_receive_gap_ms=cadence(local_times), local_latency_ms=latency(local_times),
                   send_jitter_ms=jitter(send), publish_jitter_ms=jitter(published),
                   send_vs_header_jitter_ms=jitter(send, headers),
                   publish_vs_header_jitter_ms=jitter(published, headers),
                   publish_vs_send_jitter_ms=jitter(published, send),
                   local_receive_vs_send_jitter_ms=jitter(local_times, send),
                   send_to_queue_ms=stats(conversion), queue_ms=stats(queue),
                   queue_to_ready_ms=stats(ready), ready_to_begin_ms=stats(dispatch),
                   mapping_ms=stats(mapping), tail_ms=stats(tail), callback_ms=stats(callback),
                   submit_latency_ms=latency(submitted), publish_latency_ms=latency(published),
                   latency_ms=latency(receive), output_hold_budget_ms=stats(output_hold),
                   output_worker_late_ms=stats(wakeup_late), output_target_to_publish_ms=stats(target_late))
    if fusion:
        summary.update(global_receive_gap_ms=cadence(receive), global_latency_ms=latency(receive),
                       global_receive_vs_send_jitter_ms=jitter(receive, send))
    misses = sum(abs(b-a-PERIOD_NS) > gap_tolerance_ms*1e6 for a, b in zip(published, published[1:]))
    issues = []
    for key in ['publish_latency_ms', 'local_latency_ms'] + (['global_latency_ms'] if fusion else []):
        if summary[key]['over_100ms']:
            issues.append(f'{key}: {summary[key]["over_100ms"]} values over 100 ms')
    if misses:
        issues.append(f'{misses} publication gaps outside 100 +/- {gap_tolerance_ms:g} ms')
    summary.update(nominal_period_ms=100, gap_tolerance_ms=gap_tolerance_ms,
                   departure_gap_violations=misses, strict_pass=not issues, strict_issues=issues)
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder', type=Path)
    p.add_argument('--strict', action='store_true',
                   help='also fail on publish or receive latency above 100 ms or excessive departure jitter')
    p.add_argument('--gap-tolerance-ms', type=float, default=5.,
                   help='soft acceptance band around 100 ms publication gaps (default +/-5 ms)')
    args = p.parse_args()
    try:
        report = analyze(args.folder, args.gap_tolerance_ms)
    except (KeyError, ValueError, OSError, TypeError, OverflowError, csv.Error) as exc:
        report = dict(directory=str(args.folder), complete=False, sequence_consistent=False,
                      strict_pass=False, error=str(exc))
    data = json.dumps(report, allow_nan=False, indent=2)
    try:
        (args.folder/'cadence.json').write_text(data + '\n', encoding='utf-8')
    except OSError as exc:
        print(json.dumps(dict(error=str(exc), complete=False)))
        return 1
    print(data)
    return int(not report['complete'] or (args.strict and not report['strict_pass']))


if __name__ == '__main__':
    raise SystemExit(main())
