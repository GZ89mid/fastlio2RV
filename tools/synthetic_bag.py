#!/usr/bin/env python3
"""Generate a deterministic synthetic ROS 2 bag and check absolute body poses.

  python3 tools/synthetic_bag.py make synthetic --frames 120 --distance 3
  python3 tools/synthetic_bag.py check synthetic/truth.csv results/slam_odom.csv

Only 'make' requires ROS 2 Python. 'check' uses the Python standard library.
The reference is analytical, in the starting body frame, with no fit, scale
correction or alignment to the estimates. This is a simulation, not C01.
"""

import argparse
from array import array
import csv
from contextlib import closing
import json
import math
from pathlib import Path
import sqlite3
import struct

NS = 1_000_000_000
T0 = 1_700_000_000 * NS
SCAN = 100_000_000
IMU_FIRST = 52_500_000
IMU_PERIOD = 5_000_000
WARMUP = 11
EXT = (0.0189, 0.02464, -0.0535)  # LiDAR origin in IMU coordinates (config/c01.yaml)
COLUMNS = 't x y z qx qy qz qw'.split()
TOPICS = [(1, '/skylandx/imu', 'sensor_msgs/msg/Imu'),
          (2, '/skylandx/lidar', 'sensor_msgs/msg/PointCloud2')]
FIELDS = [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7), ('timestamp', 16, 8)]
POINT = struct.Struct('<ffffd')
QOS = '''- history: 3
  depth: 0
  reliability: 1
  durability: 2
  deadline:
    sec: 9223372036
    nsec: 854775807
  lifespan:
    sec: 9223372036
    nsec: 854775807
  liveliness: 1
  liveliness_lease_duration:
    sec: 9223372036
    nsec: 854775807
  avoid_ros_namespace_conventions: false'''


class Motion:
    """Quintic rest-to-rest translation along world X. No rotation or noise."""
    def __init__(self, frames, distance):
        self.distance = distance
        self.start = 2.0
        self.duration = min(5.5, frames * SCAN / NS - self.start - 1.5)

    def position(self, t):
        u = (t - self.start) / self.duration
        if u <= 0:
            return 0.0
        if u >= 1:
            return self.distance
        return self.distance * u**3 * (10.0 + u * (-15.0 + 6.0 * u))

    def acceleration(self, t):
        u = (t - self.start) / self.duration
        if not 0.0 < u < 1.0:
            return 0.0
        return (60.0 * self.distance / self.duration**2) * u * (1.0 - u) * (1.0 - 2.0 * u)


def rays(count, distance):
    # A closed, asymmetric room with six planes. The first and last returns
    # are at the scan bounds. The vertical sequence is coprime to filter_num=3.
    x0, y0, z0 = EXT
    for i in range(count):
        u = i / (count - 1)
        yaw = 2.0 * math.pi * (i + 0.5) / count
        pitch = math.radians(-54.0 + 114.0 * (((13 * i) % 32) + 0.5) / 32)
        dx = math.cos(pitch) * math.cos(yaw)
        dy = math.cos(pitch) * math.sin(yaw)
        dz = math.sin(pitch)
        # Only the X wall distance depends on motion.
        wall_x = (max(0.0, distance) + 4.41 if dx > 0 else min(0.0, distance) - 4.78) - x0
        wall_y = (4.27 if dy > 0 else -3.54) - y0
        wall_z = (2.83 if dz > 0 else -1.37) - z0
        limit = min(wall_y / dy if dy else math.inf, wall_z / dz if dz else math.inf)
        yield (round(u * SCAN), dx, dy, dz, wall_x, limit, float(35 + i % 97))


def cloud_bytes(scan_ns, geometry, motion):
    # Evaluate every ray at its own acquisition time. The mapper must
    # deskew the moving sensor against the original stationary walls.
    data = bytearray(len(geometry) * POINT.size)
    for i, (offset, dx, dy, dz, wall_x, limit, intensity) in enumerate(geometry):
        t = scan_ns + offset
        x_range = (wall_x - motion.position(t / NS)) / dx if dx else math.inf
        r = min(x_range, limit)
        POINT.pack_into(data, i * POINT.size, r * dx, r * dy, r * dz, intensity, (T0 + t) / NS)
    return array('B', data)


def storage(db):
    db.executescript("""
        CREATE TABLE schema(schema_version INTEGER PRIMARY KEY,ros_distro TEXT NOT NULL);
        INSERT INTO schema VALUES (3,'humble');
        CREATE TABLE metadata(id INTEGER PRIMARY KEY,metadata_version INTEGER NOT NULL,metadata TEXT NOT NULL);
        CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT NOT NULL,type TEXT NOT NULL,
                            serialization_format TEXT NOT NULL,offered_qos_profiles TEXT NOT NULL);
        CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER NOT NULL,timestamp INTEGER NOT NULL,
                              data BLOB NOT NULL);
        CREATE INDEX timestamp_idx ON messages(timestamp ASC);
    """)
    db.executemany('INSERT INTO topics VALUES (?,?,?,?,?)',
                   [(idx, name, kind, "cdr", QOS) for idx, name, kind in TOPICS])


def metadata(path, frames, imu_count):
    start = T0 + IMU_FIRST
    duration = (imu_count - 1) * IMU_PERIOD
    text = f"""rosbag2_bagfile_information:
  version: 5
  storage_identifier: sqlite3
  duration:
    nanoseconds: {duration}
  starting_time:
    nanoseconds_since_epoch: {start}
  message_count: {frames + imu_count}
  topics_with_message_count:
"""
    for idx, name, kind in TOPICS:
        text += f"""    - topic_metadata:
        name: {name}
        type: {kind}
        serialization_format: cdr
        offered_qos_profiles: {json.dumps(QOS)}
      message_count: {imu_count if idx == 1 else frames}
"""
    text += f"""  compression_format: ""
  compression_mode: ""
  relative_file_paths:
    - {path.name}
  files:
    - path: {path.name}
      starting_time:
        nanoseconds_since_epoch: {start}
      duration:
        nanoseconds: {duration}
      message_count: {frames + imu_count}
"""
    (path.parent / 'metadata.yaml').write_text(text, encoding='utf-8')


def make(args):
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Imu, PointCloud2, PointField
    if args.frames < 50 or not 1200 <= args.points <= 200000 or not math.isfinite(args.distance):
        raise ValueError('Use >=50 frames, 1200..200000 points and finite distance in metres')
    motion = Motion(args.frames, args.distance)
    geometry = list(rays(args.points, args.distance))
    cloud = PointCloud2()
    cloud.header.frame_id = 'skylandx_frame'
    cloud.fields = [PointField(name=name, offset=offset, datatype=kind, count=1)
                    for name, offset, kind in FIELDS]
    cloud.width, cloud.height = args.points, 1
    cloud.point_step = POINT.size
    cloud.row_step = cloud.point_step * cloud.width
    cloud.is_bigendian, cloud.is_dense = False, True
    imu = Imu()
    imu.header.frame_id = 'imu_frame'
    imu.orientation.w = 1.0
    imu.orientation_covariance[0] = -1.0
    imu.linear_acceleration.z = 9.81
    args.output.mkdir(parents=True, exist_ok=False)
    bag = args.output / 'synthetic_0.db3'
    count = 0
    with closing(sqlite3.connect(bag)) as db, db, (args.output / 'truth.csv').open(
            'w', encoding='utf-8', newline='') as output:
        storage(db)
        writer = csv.writer(output)
        writer.writerow(COLUMNS)
        for i in range(args.frames):
            start = i * SCAN
            end = start + SCAN
            # Last scan includes a sample beyond its +115 ms replay cutoff.
            stop = end + (20_000_000 if i + 1 == args.frames else 0)
            while IMU_FIRST + count * IMU_PERIOD < stop:
                t = IMU_FIRST + count * IMU_PERIOD
                imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(T0 + t, NS)
                imu.linear_acceleration.x = motion.acceleration(t / NS)
                db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES (1,?,?)',
                           (T0 + t, serialize_message(imu)))
                count += 1
            cloud.header.stamp.sec, cloud.header.stamp.nanosec = divmod(T0 + start, NS)
            cloud.data = cloud_bytes(start, geometry, motion)
            # SQLite arrival at scan completion, header at scan start.
            db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES (2,?,?)',
                       (T0 + end, serialize_message(cloud)))
            writer.writerow([end / NS, motion.position(end / NS), 0, 0, 0, 0, 0, 1])
        if count != args.frames * 20 - 6:
            raise RuntimeError('Incorrect IMU coverage')
    metadata(bag, args.frames, count)
    info = dict(source='simulation', lidar=args.frames, imu=count, points_per_scan=args.points,
                t0_ns=T0, scan_ns=SCAN, imu_first_ns=IMU_FIRST, imu_period_ns=IMU_PERIOD,
                warmup=WARMUP, expected_poses=args.frames - WARMUP, distance_m=args.distance,
                move_start_s=motion.start, move_duration_s=motion.duration, lidar_in_body_m=EXT)
    (args.output / 'manifest.json').write_text(json.dumps(info, indent=2) + '\n', encoding='utf-8')
    return info

def poses(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        reader = csv.reader(f)
        if next(reader, []) != COLUMNS:
            raise ValueError(f'{path}: expected {COLUMNS}')
        rows = [tuple(map(float, row)) for row in reader]
    for i, row in enumerate(rows):
        if (len(row) != 8 or not all(map(math.isfinite, row))
                or abs(math.hypot(*row[4:]) - 1) > 1e-5 or (i and rows[i-1][0] >= row[0])):
            raise ValueError(f'{path}: invalid pose {i}')
    return rows


def relative(a, b):
    # Translation of inv(T_a) * T_b, expressed in a's local body frame.
    dx, dy, dz = (q - p for p, q in zip(a[1:4], b[1:4]))
    x, y, z, w = a[4:]
    scale = 2.0 / (x*x + y*y + z*z + w*w)
    return (dx + scale * (-(y*y + z*z)*dx + (x*y + w*z)*dy + (x*z - w*y)*dz),
            dy + scale * ((x*y - w*z)*dx - (x*x + z*z)*dy + (y*z + w*x)*dz),
            dz + scale * ((x*z + w*y)*dx + (y*z - w*x)*dy - (x*x + y*y)*dz))


def degrees(a, b):
    # The reference orientation is fixed at identity for this generator.
    # Normalized quaternion chords handle q and -q identically.
    qa = [v / math.hypot(*a[4:]) for v in a[4:]]
    qb = [v / math.hypot(*b[4:]) for v in b[4:]]
    chord = min(math.dist(qa, qb), math.dist(qa, [-v for v in qb]))
    return math.degrees(4 * math.asin(min(1.0, 0.5 * chord)))


def rms(values):
    return math.sqrt(math.fsum(v*v for v in values) / len(values))


def check(args):
    ref, est = poses(args.truth), poses(args.estimate)
    if args.warmup < 0 or len(ref) != len(est) + args.warmup or not 1 <= args.lag < len(est):
        raise ValueError(f'Expected {len(ref)-args.warmup} poses after warmup, found {len(est)}. '
                         'Lag must fit the evaluated sequence.')
    if any(abs(p[0] - (i+1)*SCAN/NS) > 1e-8 or p[4:] != (0, 0, 0, 1) for i, p in enumerate(ref)):
        raise ValueError('Expected synthetic scan-end truth with fixed identity orientation')
    ref = ref[args.warmup:]
    dt = [abs(p[0] - q[0]) for p, q in zip(ref, est)]
    # A nanosecond stamp passing through a double at epoch T0 can lose ~0.25 us.
    if max(dt) > 2e-6:
        raise ValueError(f'Scan-end timestamp mismatch: maximum {max(dt)*1e6:.3f} us')
    ate = [math.dist(p[1:4], q[1:4]) for p, q in zip(ref, est)]
    angle = [degrees(p, q) for p, q in zip(ref, est)]
    rpe = [math.dist(relative(a, b), relative(c, d))
           for a, b, c, d in zip(ref, ref[args.lag:], est, est[args.lag:])]
    rotation = [degrees(a, b) for a, b in zip(est, est[args.lag:])]
    return dict(source='simulation', alignment='none', poses=len(est), warmup=args.warmup,
                max_time_error_us=max(dt)*1e6, ate_rmse_m=rms(ate), ate_max_m=max(ate),
                final_error_m=ate[-1], ate_rotation_rmse_deg=rms(angle),
                lag_frames=args.lag, lag_s=args.lag * SCAN / NS, pairs=len(rpe),
                rpe_rmse_m=rms(rpe), rpe_max_m=max(rpe), rpe_rotation_rmse_deg=rms(rotation))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True)
    generate = commands.add_parser('make', help='Create a new synthetic bag directory')
    generate.add_argument('output', type=Path)
    generate.add_argument('--frames', type=int, default=120)
    generate.add_argument('--distance', type=float, default=3.0, help='Signed translation in metres, 0 for rest')
    generate.add_argument('--points', type=int, default=21600)
    generate.set_defaults(fn=make)
    evaluate = commands.add_parser('check', help='Validate scan-end times and evaluate poses')
    evaluate.add_argument('truth', type=Path)
    evaluate.add_argument('estimate', type=Path)
    evaluate.add_argument('--warmup', type=int, default=WARMUP)
    evaluate.add_argument('--lag', type=int, default=10, help='RPE horizon in frames')
    evaluate.set_defaults(fn=check)
    args = parser.parse_args()
    print(json.dumps(args.fn(args), sort_keys=True, allow_nan=False))


if __name__ == '__main__':
    main()
