#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Verify a common C01 window and print CSV. No ROS or K3 required."""
import argparse
import csv
import json
import re
import sys
from pathlib import Path
from cadence import analyze
from verify import verify, require

def summarize(folder):
    identity, summary = verify(folder)
    m = json.loads((folder/'metrics.json').read_text())
    run = json.loads((folder/'run.json').read_text())
    log = (folder/'mapping.log').read_text(errors='replace')
    mode = run['env'].get('K3_SPINE_FILTER','off')
    matches = re.findall(r'K3_SPINE calls=(\d+) compact=(\d+) dispatched=(\d+)',log)
    require(len(matches)==int(mode!='off'), 'missing or unexpected operator statistics')
    calls,hits,jobs = map(int,matches[0]) if matches else (0,0,0)
    require(0<=jobs<=hits<=calls and (hits>0)==(mode!='off') and
            (jobs>0)==(mode=='pool'), 'unexpected operator path')
    gain = sum(map(int,re.findall(r'K3_WORK stage=gain .*?cpu_ns=(\d+)',log)))*1e-9
    stages = [tuple(map(int, vals)) for vals in re.findall(
        r'K3 LIO frame=\d+ .*?update_ns=(\d+) match_ns=(\d+) jacobian_ns=(\d+)',log)]
    require(len(stages)==m['poses']-1, 'incomplete filter traces')
    update,match,jacobian = [sum(col)*1e-9 for col in zip(*stages)]
    c = analyze(folder)
    require(c['complete'] and c['sequence_consistent'], 'incomplete timing data')
    def gaps(key):
        v=c[key+'_gap_ms']
        return v['count']-v['within_95_105ms']
    require(m['continuous'] and m['x']==4 and str(m['a'])=='8', 'wrong core limits')
    common = {k:v for k,v in run['env'].items() if k.startswith(('OMP_','K3_')) and k!='K3_SPINE_FILTER'}
    require(summary['map_sha'] is not None, 'missing local map')
    return (identity,summary['odom_sha'],summary['map_sha'],common),dict(
        run=folder.name,mode=mode,poses=m['poses'],calls=calls,compact=hits,pool=jobs,
        x_s=m['x100_s'],a_s=m['ai_s'],gain_a_s=gain,total_s=m['cpu_s'],
        x_cores=m['mean_x100'],a_cores=m['ai_s']/m['elapsed_s'],
        update_s=update,match_s=match,jacobian_s=jacobian,other_update_s=update-match-jacobian,
        mapping_mean=c['mapping_ms']['mean'],mapping_p99=c['mapping_ms']['p99'],
        receive_p99=m['p99_ms'],receive_max=m['p100_ms'],hz=c['publish_gap_ms']['hz'],
        pub_gaps=gaps('publish'),rx_gaps=gaps('receive'),strict=c['strict_pass'],
        missed=c['missed_slots'],peak_mib=m['peak_mib'],odom_sha=m['odom_sha'],map_sha=m['map_sha'])

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results',nargs='+',type=Path)
    ref=None
    for folder in parser.parse_args().results:
        key,row=summarize(folder)
        if ref is None:
            ref=key
            writer=csv.DictWriter(sys.stdout,fieldnames=row.keys(),lineterminator='\n')
            writer.writeheader()
        require(key==ref, 'input, output or controls differ at '+str(folder))
        writer.writerow(row)
