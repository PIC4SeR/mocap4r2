#!/usr/bin/env python3
"""Velocity accuracy of the robot odometry against a frame-clock reference.

The Vicon captures exactly every 1/rate s, so a central difference of the
recorded 2.0 poses over +-K frames, timed by frame number, is a reference
velocity free of network timing. Each replay's /vicon/odom is matched to its
Vicon frame by position (map = mocap - root2map, no rotation) and its vx/wz are
compared with the reference. All pipelines share the filter parameters, so
the filter lag is common and differences come from stamping and frame loss.

Usage: stamping_accuracy.py <record_bag> <label>=<replay_dir>[:old|new] ...
"""

import argparse
import math

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read(path, topic):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    cls = get_message(types[topic])
    while r.has_next():
        yield deserialize_message(r.read_next()[1], cls)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def key(x, y):
    return (round(x, 5), round(y, 5))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('record_bag')
    ap.add_argument('replays', nargs='+', help='label=replay_dir:old|new')
    ap.add_argument('--body', default='Jackal')
    ap.add_argument('--topic', default='/v2/rigid_bodies', help='2.0 stream in the record bag')
    ap.add_argument('--rate', type=float, default=100.0)
    ap.add_argument('--half', type=int, default=5, help='reference half window [frames]')
    ap.add_argument('--max-step', type=float, default=0.05,
                    help='skip reference windows with a step larger than this [m/frame] (Vicon flips)')
    ap.add_argument('--root2map', type=float, nargs=2, default=[2.2078, 1.791])
    a = ap.parse_args()

    # Recorded 2.0 frames: frame number -> pose (tracked only).
    fr = {}
    for m in read(a.record_bag, a.topic):
        for b in m.rigid_bodies:
            if b.name == a.body and b.tracking_valid:
                p = b.pose.position
                fr[m.frame_number] = (p.x - a.root2map[0], p.y - a.root2map[1],
                                      yaw_of(b.pose.orientation))
    by_pos = {key(x, y): n for n, (x, y, _) in fr.items()}

    # Reference velocity at frame n: +-half frames, both present.
    ref = {}
    h = a.half
    for n, (x, y, yaw) in fr.items():
        if n - h in fr and n + h in fr:
            win = [fr[k] for k in range(n - h, n + h + 1) if k in fr]
            if any(math.hypot(b[0] - c[0], b[1] - c[1]) > a.max_step for b, c in zip(win, win[1:])):
                continue  # a flip or mislabel inside the window: no reference
            x0, y0, w0 = fr[n - h]
            x1, y1, w1 = fr[n + h]
            dt = 2 * h / a.rate
            vx_map, vy_map = (x1 - x0) / dt, (y1 - y0) / dt
            vx = math.cos(yaw) * vx_map + math.sin(yaw) * vy_map  # body frame
            wz = math.atan2(math.sin(w1 - w0), math.cos(w1 - w0)) / dt
            ref[n] = (vx, wz)

    results = {}
    for spec in a.replays:
        label, rest = spec.split('=', 1)
        path, version = rest.rsplit(':', 1)
        est = {}
        for m in read(f'{path}/{version}', '/vicon/odom'):
            p = m.pose.pose.position
            n = by_pos.get(key(p.x, p.y))
            if n is not None:
                est[n] = (m.twist.twist.linear.x, m.twist.twist.angular.z)
        results[label] = est

    common = set(ref)
    for est in results.values():
        common &= set(est)
    common = sorted(common)
    R = np.array([ref[n] for n in common])
    moving = (np.abs(R[:, 0]) > 0.05) | (np.abs(R[:, 1]) > 0.1)
    print(f'reference: {len(ref)} frames; common to all pipelines: {len(common)} '
          f'({int(moving.sum())} moving, {int((~moving).sum())} at rest)')
    print('|error| vs reference: median / p95 / RMS (vx m/s, wz rad/s)')
    print(f'{"pipeline":22s} {"vx moving":>24s} {"wz moving":>24s} {"vx rest":>24s} {"wz rest":>24s}')

    def stat(e):
        if len(e) == 0:
            return '-'  # e.g. no motion in the recording
        e = np.abs(e)
        return f'{np.median(e):.4f} / {np.percentile(e, 95):.4f} / {np.sqrt(np.mean(e ** 2)):.4f}'
    for label, est in results.items():
        E = np.array([est[n] for n in common]) - R
        mv, rs = E[moving], E[~moving]
        print(f'{label:22s} {stat(mv[:, 0]):>24s} {stat(mv[:, 1]):>24s} '
              f'{stat(rs[:, 0]):>24s} {stat(rs[:, 1]):>24s}')


if __name__ == '__main__':
    main()
