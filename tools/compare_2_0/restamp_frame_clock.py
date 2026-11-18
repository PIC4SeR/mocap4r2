#!/usr/bin/env python3
"""Re-stamp the 2.0 stream of a record.sh bag from the Vicon frame clock.

Offline test of frame-clock stamping before it goes into the driver. Every
/v2/rigid_bodies frame gets

    stamp_k = frame_number_k / rate + offset_k

where offset_k follows the lower envelope of (arrival stamp - frame_number/rate)
over the last --window seconds (the frames that came with the least network
delay), moving by at most --slew seconds per frame. Causal (the driver can do
the same live) and strictly increasing as long as slew < 1/rate. The arrival
stamp in the bag is the 2.0 driver's (reception - Vicon-reported latency).

Everything else (/rigid_bodies of the old driver, /diagnostics, the recording
times used for playback) is copied unchanged.

Usage: restamp_frame_clock.py <record_bag> <output_bag> [--rate 100] [--window 10] [--slew 1e-4]
"""

import argparse
from collections import deque
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message


class FrameClock:
    """Causal frame-number -> time mapping (the logic the driver would run)."""

    def __init__(self, rate, window, slew):
        self.period = 1.0 / rate
        self.window = window
        self.slew = slew
        self.offset = None
        self.env = deque()  # (arrival, e) with increasing e: sliding-window minimum

    def stamp(self, frame_number, arrival):
        e = arrival - frame_number * self.period
        while self.env and self.env[-1][1] >= e:
            self.env.pop()
        self.env.append((arrival, e))
        while self.env[0][0] < arrival - self.window:
            self.env.popleft()
        target = self.env[0][1]
        if self.offset is None:
            self.offset = target
        else:
            self.offset += max(-self.slew, min(self.slew, target - self.offset))
        return frame_number * self.period + self.offset


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('record_bag')
    ap.add_argument('output_bag')
    ap.add_argument('--topic', default='/v2/rigid_bodies')
    ap.add_argument('--rate', type=float, default=100.0, help='Vicon frame rate [Hz]')
    ap.add_argument('--window', type=float, default=10.0, help='envelope window [s]')
    ap.add_argument('--slew', type=float, default=1e-4, help='max offset change per frame [s]')
    args = ap.parse_args()
    if args.slew >= 1.0 / args.rate:
        sys.exit('slew must be smaller than one frame period (monotonic stamps)')

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.record_bag, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=args.output_bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {}
    for meta in reader.get_all_topics_and_types():
        writer.create_topic(meta)
        types[meta.name] = meta.type
    if args.topic not in types:
        sys.exit(f'{args.topic} not in {args.record_bag}')
    cls = get_message(types[args.topic])
    clock = FrameClock(args.rate, args.window, args.slew)
    n = shifts = 0
    prev = None
    while reader.has_next():
        topic, data, recv = reader.read_next()
        if topic == args.topic:
            msg = deserialize_message(data, cls)
            arrival = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            t = clock.stamp(msg.frame_number, arrival)
            if prev is not None and t <= prev:
                shifts += 1
            prev = t
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(round(t * 1e9)), 10**9)
            data = serialize_message(msg)
            n += 1
        writer.write(topic, data, recv)
    del writer
    print(f'{n} frames of {args.topic} re-stamped; non-increasing stamps: {shifts}')


if __name__ == '__main__':
    main()
