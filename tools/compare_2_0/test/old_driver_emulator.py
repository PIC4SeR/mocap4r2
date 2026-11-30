#!/usr/bin/env python3
"""Republish a 2.0 stream (/v2/rigid_bodies) the way the pre-2.0 driver did.

For the self-test only (no Vicon needed): /rigid_bodies as mocap4r2_msgs with
- header stamp = now() at publish time (the old driver ignored the Vicon latency),
- frame_number = its own counter, incremented twice per frame like the old driver,
- names "Subject.Subject",
- untracked bodies as an all-zero pose (what the old driver received from the SDK),
- a fraction of frames published twice (ClientPull returning the same frame).
"""
import random

import rclpy
from rclpy.node import Node
from mocap4r2_interfaces.msg import RigidBodies as NewBodies
from mocap4r2_msgs.msg import RigidBodies as OldBodies, RigidBody as OldBody


class Emulator(Node):
    def __init__(self):
        super().__init__('old_driver_emulator')
        self.dup = self.declare_parameter('duplicate_probability', 0.02).value
        self.count = 0
        self.pub = self.create_publisher(OldBodies, '/rigid_bodies', 1000)
        self.create_subscription(NewBodies, '/v2/rigid_bodies', self.on_frame, 100)

    def on_frame(self, msg):
        out = OldBodies()
        out.header.frame_id = msg.header.frame_id
        for b in msg.rigid_bodies:
            ob = OldBody()
            ob.rigid_body_name = f'{b.name}.{b.name}'
            if b.tracking_valid:
                ob.pose = b.pose
            else:
                # The SDK gave the old driver zeros for an occluded segment. A
                # default Pose has w = 1 in ROS 2, so zero it explicitly.
                ob.pose.orientation.w = 0.0
            out.rigidbodies.append(ob)
        for _ in range(2 if random.random() < self.dup else 1):
            out.header.stamp = self.get_clock().now().to_msg()
            out.frame_number = self.count
            self.count += 2
            self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(Emulator())


if __name__ == '__main__':
    main()
