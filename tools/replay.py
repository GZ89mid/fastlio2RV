#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Run a Linux CPU-only PointCloud2/IMU replay, paced or continuous."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import sqlite3
import struct
import subprocess
import time

import psutil
import rclpy
from sensor_msgs.msg import PointCloud2, Imu
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from verify import check_libraries

ROOT=Path(__file__).resolve().parents[1]

def header(buf):
    sec,ns=struct.unpack_from('<iI',buf,4)
    return sec*10**9+ns

def records(db,name):
    key,=db.execute("select id from topics where name=? and serialization_format='cdr'",(name,)).fetchone()
    for buf, in db.execute("select data from messages where topic_id=? order by timestamp",(key,)):
        yield buf

def sample(pid,elapsed,threads,mask):
    for t in Path(f'/proc/{pid}/task').iterdir():
        i=int(t.name)
        try:
            cpus=sorted(os.sched_getaffinity(i))
            ns=int((t/'schedstat').read_text().split()[0])
            cpu=int((t/'stat').read_text().rsplit(')',1)[1].split()[36])
        except (ProcessLookupError,FileNotFoundError):
            continue
        if cpu not in cpus or not set(cpus).issubset(mask):
            raise RuntimeError(f'Thread {i} on CPU {cpu} with mask {cpus}, expected a subset of {mask}')
        threads.append((elapsed,i,' '.join(map(str,cpus)),cpu,ns))

def loaded(pid):
    paths=set()
    for line in Path(f'/proc/{pid}/maps').read_text().splitlines():
        fields=line.split(maxsplit=5)
        if len(fields)==6 and 'x' in fields[1] and fields[5].startswith('/'):
            paths.add(fields[5])
    check_libraries(paths)
    return paths

def write(out,name,keys,rows):
    with (out/name).open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(keys.split())
        w.writerows(rows)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('bag',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--exe',type=Path,default=ROOT/'install/lib/fastlio2rv/odometry_node')
    available=sorted(os.sched_getaffinity(0))
    p.add_argument('--x',type=int,default=min(4,len(available)),help='mapper CPU count within current affinity')
    p.add_argument('--player-cpu',type=int,help='optional CPU for the player only')
    p.add_argument('--frames',type=int,default=0,help='zero runs the full recording')
    p.add_argument('--align-gravity',choices=['true','false'],help='override initial roll/pitch alignment from YAML')
    p.add_argument('--continuous',action='store_true')
    p.add_argument('--no-map',action='store_true')
    args=p.parse_args()
    if not 1<=args.x<=len(available): p.error('invalid CPU count for current affinity')
    mask=available[:args.x]
    if args.player_cpu is not None:
        if args.player_cpu not in available: p.error('player CPU is outside current affinity')
        os.sched_setaffinity(0,{args.player_cpu})
    if args.frames and args.frames<12: p.error('need at least 12 scans including initialization')
    out=args.out.resolve()
    out.mkdir(parents=True)
    dbfile,=args.bag.glob('*.db3')
    db=sqlite3.connect(dbfile.resolve().as_uri()+'?mode=ro',uri=True)
    mid=bool(db.execute("select 1 from topics where name='/livox/lidar'").fetchone())
    base='/livox/' if mid else '/skylandx/'
    cfg='mid360_bag.yaml' if mid else 'c01.yaml'
    env=dict(os.environ,OMP_NUM_THREADS=str(args.x),OPENBLAS_NUM_THREADS='1',OMP_WAIT_POLICY='PASSIVE',
        K3_TRACE='1')
    cmd=['taskset','-c',','.join(map(str,mask)),str(args.exe),'--ros-args',
         '--params-file',str(ROOT/'config/mapping.yaml'),'--params-file',str(ROOT/'config'/cfg),
         '-p','local_rate:=100.0']
    if args.align_gravity is not None:
        cmd+=['-p','lio_builder.align_gravity:='+args.align_gravity]
    if not args.no_map: cmd+=['-p','save_local_pcd:='+str(out/'local.pcd')]
    (out/'run.json').write_text(json.dumps(dict(cmd=cmd,bag=str(dbfile),x=args.x,a='0',continuous=args.continuous,
        cpus=mask,player_cpus=sorted(os.sched_getaffinity(0)),
        exe_sha=hashlib.sha256(args.exe.read_bytes()).hexdigest(),
        frames=args.frames,env={k:v for k,v in env.items() if k.startswith(('K3_','OMP_','OPENBLAS_','ROS_DOMAIN','ROS_LOCALHOST','FASTRTPS_DEFAULT_PROFILES_FILE'))}),indent=2))
    rclpy.init(args=[])
    node=rclpy.create_node('fastlio2rv_replay')
    lidar=node.create_publisher(PointCloud2,base+'lidar',50)
    imu=node.create_publisher(Imu,base+'imu',2000)
    scans,poses,tfs,threads,rss=[],[],[],[],[]
    def pose(m):
        now=time.monotonic_ns()
        if m.header.frame_id!='local' or m.child_frame_id!='body': raise RuntimeError('frame mismatch')
        t=m.header.stamp
        xyz,q=m.pose.pose.position,m.pose.pose.orientation
        poses.append((t.sec*10**9+t.nanosec,now,xyz.x,xyz.y,xyz.z,q.x,q.y,q.z,q.w))
    def tf(msg):
        for m in msg.transforms:
            if m.header.frame_id=='local' and m.child_frame_id=='body':
                t=m.header.stamp
                xyz,q=m.transform.translation,m.transform.rotation
                tfs.append((t.sec*10**9+t.nanosec,xyz.x,xyz.y,xyz.z,q.x,q.y,q.z,q.w))
    node.create_subscription(Odometry,'/slam_odom',pose,1024)
    node.create_subscription(TFMessage,'/tf',tf,1024)
    if node.count_publishers('/slam_odom') or node.count_subscribers(base+'lidar'): raise RuntimeError('ROS domain in use')
    log=(out/'mapping.log').open('w')
    proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,env=env)
    ps=psutil.Process(proc.pid)
    def spin(dt=.02):
        if proc.poll() is not None: raise RuntimeError(f'mapper exited: {out}/mapping.log')
        rclpy.spin_once(node,timeout_sec=dt)
    try:
        deadline=time.monotonic()+45
        while not (lidar.get_subscription_count() and imu.get_subscription_count() and node.count_publishers('/slam_odom') and node.count_publishers('/tf')):
            if time.monotonic()>deadline: raise RuntimeError('ROS discovery timeout')
            spin()
        time.sleep(.3)
        if Path(f'/proc/{proc.pid}/exe').resolve()!=args.exe.resolve():
            raise RuntimeError('Unexpected mapper binary')
        libs=loaded(proc.pid)
        raw=iter(records(db,base+'imu'))
        last=k=0
        start_cpu=sum(ps.cpu_times()[:2])
        sample(proc.pid,0,threads,mask)
        start=time.monotonic()
        next_sample=start
        first=None
        for seq,cloud in enumerate(records(db,base+'lidar')):
            if args.frames and seq>=args.frames: break
            stamp=header(cloud)
            if first is None: first=stamp
            if args.continuous:
                due=start+(stamp-first)/1e9
                while time.monotonic()<due: spin(max(0,min(.01,due-time.monotonic())))
            while last<stamp+115000000:
                buf=next(raw,None)
                if buf is None: break
                last=header(buf)
                imu.publish(buf)
                k+=1
            scans.append((stamp,time.monotonic_ns()))
            lidar.publish(cloud)
            if not args.continuous:
                if seq<11: spin(.05)
                else:
                    deadline=time.monotonic()+15
                    while not poses or poses[-1][0]<stamp+85000000:
                        if time.monotonic()>=deadline: raise RuntimeError(f'pose timeout at {seq+1}')
                        spin()
            if time.monotonic()>=next_sample:
                sample(proc.pid,time.monotonic()-start,threads,mask)
                rss.append(ps.memory_info().rss)
                next_sample=time.monotonic()+.5
            if (seq+1)%100==0: print(seq+1,len(poses),flush=True)
        if not args.frames:
            for buf in raw:
                imu.publish(buf)
                k+=1
        deadline=time.monotonic()+45
        while time.monotonic()<deadline and (len(poses)<len(scans)-11 or len(tfs)<len(poses)):
            if args.continuous and poses and time.monotonic_ns()-poses[-1][1]>7e9: break
            spin()
        if env.get('K3_RT_POSE')=='1' and len(poses)==len(scans)-11:
            # The state is final before ordered map insertion. Count the
            # complete last update in the processor-time window as well.
            token=f'K3_FRAME synced={len(scans)} '.encode()
            while token not in (out/'mapping.log').read_bytes():
                if time.monotonic()>=deadline: raise RuntimeError('incomplete final map update')
                spin(.005)
        end_cpu=sum(ps.cpu_times()[:2])
        wall=time.monotonic()-start
        sample(proc.pid,wall,threads,mask)
        rss.append(ps.memory_info().rss)
        libs.update(loaded(proc.pid))
        (out/'loaded.txt').write_text('\n'.join(sorted(libs))+'\n')
        drain=time.monotonic()+.55
        while time.monotonic()<drain: spin()
    finally:
        if proc.poll() is None: proc.send_signal(signal.SIGINT)
        try: proc.wait(timeout=80)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise
        log.close()
        db.close()
        node.destroy_node()
        rclpy.shutdown()
    def seconds(t):
        s,n=divmod(t,10**9)
        return s+n*1e-9
    rows=[(seconds(t)-seconds(first),*p) for t,_,*p in poses]
    write(out,'slam_odom.csv','t x y z qx qy qz qw',rows)
    write(out,'tf.csv','stamp_ns x y z qx qy qz qw',tfs)
    write(out,'threads.csv','wall_s tid allowed last_cpu sched_ns',threads)
    write(out,'scans.csv','lidar_stamp_ns lidar_monotonic_ns',scans)
    lat=[]
    index=0
    for t,now,*_ in poses:
        while index<len(scans) and t-scans[index][0]>120000000: index+=1
        if index>=len(scans) or not 80000000<=t-scans[index][0]<=120000000: raise ValueError('invalid scan pairing')
        h,rx=scans[index]
        lat.append((index,h,t,rx,now,(t-h)/1e6,(now-rx)/1e6))
        index+=1
    write(out,'latency.csv','scan_index lidar_stamp_ns scan_end_ns lidar_monotonic_ns odom_monotonic_ns scan_duration_ms latency_ms',lat)
    times=sorted(r[-1] for r in lat)
    text=(out/'mapping.log').read_text()
    totals=re.search(r'Input totals: lidar=(\d+) imu=(\d+) synced=(\d+) pending_scans=(\d+)',text)
    valid=(proc.returncode==0 and totals is not None and tuple(map(int,totals.groups()))==(len(scans),k,len(scans),0)
        and 'queue full' not in text and len(rows)==len(scans)-11 and times and times[0]>=0
        and (not args.frames or args.frames==len(scans))
        and tfs==[(t,*r) for t,_,*r in poses] and all(math.isfinite(x) for r in rows for x in r))
    def sha(f):
        return hashlib.sha256((out/f).read_bytes()).hexdigest() if (out/f).is_file() else None
    cpu=end_cpu-start_cpu
    # Keep the zero accelerator fields for previous K3 telemetry readers.
    summary=dict(valid=bool(valid),lidar=len(scans),imu=k,poses=len(poses),tf=len(tfs),x=args.x,a='0',
        continuous=args.continuous,elapsed_s=wall,cpu_start_s=start_cpu,cpu_end_s=end_cpu,
        cpu_s=cpu,mean_cpu_cores=cpu/wall,ai_s=0.,x100_s=cpu,mean_x100=cpu/wall,
        peak_mib=max(rss)/2**20,odom_sha=sha('slam_odom.csv'),map_sha=sha('local.pcd'),
        queue_errors=text.count('queue full'),received=list(map(int,totals.groups())) if totals else None,
        **{f'p{q}_ms':times[math.ceil(len(times)*q/100)-1] if times else None for q in [50,95,99,100]})
    (out/'metrics.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary),flush=True)
    if not valid: raise SystemExit(2)

if __name__=='__main__': main()
