#!/usr/bin/env python3
"""Stand-in for the Quest hand tracking publisher, for tests and demos.

Publishes a synthetic hand (hand_retarget_core.synthetic_hand) on quest/hand/<side>/joints
(PoseArray, 26 XR Hands joints, frame base_footprint). grip cycles 0 (open) .. 1 (fist) with
period_s; the wrist circles radius_m around center_xyz, palm down or (palm:=in) facing the other hand, thumb up.
"""

import math

from geometry_msgs.msg import Pose, PoseArray
from hand_retarget_core import rpy_to_matrix, synthetic_hand
import numpy as np
import rclpy
from rclpy.node import Node


def matrix_to_quat(r):
    w = math.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2.0
    x = math.copysign(
        math.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2.0, r[2, 1] - r[1, 2]
    )
    y = math.copysign(
        math.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2.0, r[0, 2] - r[2, 0]
    )
    z = math.copysign(
        math.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2.0, r[1, 0] - r[0, 1]
    )
    return x, y, z, w


class FakeQuestHand(Node):
    def __init__(self):
        super().__init__('fake_quest_hand')
        p = self.declare_parameter
        self.side = p('side', 'right').value
        self.period = p('period_s', 6.0).value
        self.radius = p('radius_m', 0.1).value
        self.center = np.array(p('center_xyz', [0.0, 0.0, 0.5]).value)
        self.grip = p('grip', -1.0).value  # >= 0: fixed grip instead of the cycle
        palm = p('palm', 'down').value   # down | in (hand frame: x along the fingers, z out of the back)
        self.roll = 0.0 if palm == 'down' else (math.pi / 2 if self.side == 'right' else -math.pi / 2)
        self.frame = p('frame_id', 'base_footprint').value
        self.pub = self.create_publisher(PoseArray, f'quest/hand/{self.side}/joints', 10)
        self.t0 = self.get_clock().now()
        self.create_timer(1.0 / p('rate_hz', 60.0).value, self.tick)

    def tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        ph = 2 * math.pi * t / self.period
        grip = self.grip if self.grip >= 0 else 0.5 - 0.5 * math.cos(ph)
        rot = rpy_to_matrix(0.0, 0.0, 0.4 * math.sin(ph)) @ rpy_to_matrix(self.roll, 0.0, 0.0)
        wrist = self.center + self.radius * np.array(
            [math.cos(ph), math.sin(ph), 0.5 * math.sin(2 * ph)]
        )
        pts = synthetic_hand(grip, self.side) @ rot.T + wrist
        q = matrix_to_quat(rot)
        msg = PoseArray()
        msg.header.frame_id, msg.header.stamp = self.frame, self.get_clock().now().to_msg()
        for x, y, z in pts:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
            msg.poses.append(pose)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeQuestHand()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
