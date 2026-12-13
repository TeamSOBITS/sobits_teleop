#!/usr/bin/env python3
"""Quest headset pose -> a floating head camera, teleoperation without a robot.

Subscribes  /tf: <base_frame> -> <hmd_frame> (the Quest app's headset pose, FLU, x forward, z up).
Publishes   pose = anchor * hmd * offset (anchor places the operator in the world, offset = eye -> camera) as
            <pose_topic> (geometry_msgs/PoseStamped in base_frame; floating_ee: the simulator's pose drive)
            when set, else <float_topic> (std_msgs/Float64MultiArray): x y z roll pitch yaw of head_float_*.
Holds the last pose while the headset pose stops (timeout_s), start_xyzrpy before the first.
Reads the /tf message directly, so the Quest clock offset does not matter.
"""

import time

from geometry_msgs.msg import PoseStamped
from hand_retarget_core import (floating_joints, intrinsic_xyz_matrix, LowPass, matrix_to_quat, pose_msg,
                                PoseFilter, quat_to_matrix, rpy_to_matrix, transform)
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage


class HeadFollowNode(Node):
    def __init__(self):
        super().__init__('head_follow')
        p = self.declare_parameter
        self.base_frame = p('base_frame', 'base_footprint').value
        self.hmd_frame = p('hmd_frame', 'hmd_odom').value
        self.anchor = transform(
            p('anchor_xyz', [0.0, 0.0, 0.0]).value,
            rpy_to_matrix(*p('anchor_rpy', [0.0, 0.0, 0.0]).value),
        )
        self.offset = transform(
            p('offset_xyz', [0.0, 0.0, 0.0]).value,
            rpy_to_matrix(*p('offset_rpy', [0.0, 0.0, 0.0]).value),
        )
        self.timeout = p('timeout_s', 0.5).value
        # Until the first headset pose: a standing operator's eyes (the joints start at the floor)
        self.start = [float(v) for v in p('start_xyzrpy', [0.0, 0.0, 1.45, 0.0, 0.3, 0.0]).value]
        alpha = p('alpha', 0.6).value
        self.filter = LowPass(alpha)
        self.pose_filter = PoseFilter(alpha)
        self.pose_topic = p('pose_topic', '').value
        if self.pose_topic:
            self.pose_pub = self.create_publisher(PoseStamped, self.pose_topic, 10)
        else:
            self.pub = self.create_publisher(
                Float64MultiArray, p('float_topic', 'head_float_controller/commands').value, 10
            )
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)
        self.pose, self.stamp, self.last = None, 0.0, None
        self.tracking = False
        self.create_timer(1.0 / p('rate_hz', 60.0).value, self.tick)

    def on_tf(self, msg):
        for t in msg.transforms:
            if t.child_frame_id == self.hmd_frame and t.header.frame_id == self.base_frame:
                r, q = t.transform.translation, t.transform.rotation
                self.pose = transform([r.x, r.y, r.z], quat_to_matrix([q.x, q.y, q.z, q.w]))
                self.stamp = time.monotonic()

    def tick(self):
        fresh = self.pose is not None and time.monotonic() - self.stamp < self.timeout
        if fresh != self.tracking:
            self.tracking = fresh
            self.get_logger().info('headset tracked' if fresh else 'headset pose lost: holding')
            if not fresh:
                self.filter.reset()
                self.pose_filter.reset()
        stamp = self.get_clock().now().to_msg()
        if self.pose_topic:
            if fresh:
                self.last = self.pose_filter(self.anchor @ self.pose @ self.offset)
            elif self.last is None:
                start = transform(self.start[:3], intrinsic_xyz_matrix(*self.start[3:]))
                self.pose_pub.publish(pose_msg(start[:3, 3], matrix_to_quat(start[:3, :3]), self.base_frame, stamp))
                return
            self.pose_pub.publish(pose_msg(*self.last, self.base_frame, stamp))
            return
        if not fresh:
            if self.last is None:
                self.pub.publish(Float64MultiArray(data=self.start))
            return
        j = floating_joints(self.anchor @ self.pose @ self.offset, self.last)
        self.last = list(self.filter(j))
        self.pub.publish(Float64MultiArray(data=[float(v) for v in self.last]))


def main():
    rclpy.init()
    node = HeadFollowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
