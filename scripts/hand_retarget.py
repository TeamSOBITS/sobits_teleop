#!/usr/bin/env python3
"""Quest hand tracking -> EN02-OP / YUBI joints, and optionally the wrist -> a floating hand.

Subscribes  <input_topic> (geometry_msgs/PoseArray): 26 XR Hands joint poses of one hand (Unity
            QuestHandPublisher, FLU, frame base_footprint); fewer poses = hand not tracked.
            ~/mode (std_msgs/String): EN02-OP 3finger | 2finger.
Publishes   <command_topic> (trajectory_msgs/JointTrajectory): finger targets for
            hand_<side>_position_controller.
            <float_topic> (std_msgs/Float64MultiArray, floating:=true): x y z roll pitch yaw
            of the floating mount.
            ~/wrist_pose (geometry_msgs/PoseStamped): hand mount target in the input frame
            (anchor not applied).
            ~/status (std_msgs/String, JSON, on change and at status_hz): side, hand, backend,
            mode, state = waiting (no hand yet) | tracked | lost (holding the last command).
Backends (param backend): rules (hand_retarget_core, angle / pinch maps) | dex
(hand_retarget_dex, DexPilot; multi-finger hands only, others fall back to rules).
Holds the last command while tracking is lost (no message for timeout_s or an untracked message).
"""

import json
import math
import os
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseArray, PoseStamped
from hand_retarget_core import (
    floating_joints,
    HandRetargeter,
    LowPass,
    N_JOINTS,
    quat_to_matrix,
    rpy_to_matrix,
    transform,
    WRIST,
)
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

YUBI_OPEN = {'default': 0.94, 'lab': 0.94, 'official': 0.7854}


def matrix_to_quat(r):
    """3x3 -> (x, y, z, w)."""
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


class HandRetargetNode(Node):
    def __init__(self):
        super().__init__('hand_retarget')
        p = self.declare_parameter
        hand = p('hand', 'en02_op').value
        side = p('side', 'right').value
        backend = p('backend', 'rules').value
        hands_dir = os.path.join(get_package_share_directory('sobits_teleop'), 'config', 'hands')
        if backend == 'dex' and not os.path.exists(os.path.join(hands_dir, 'dex', f'{hand}.yaml')):
            self.get_logger().warn(
                f'no dex-retargeting config for {hand} (1-DoF grippers use the rules pinch map)'
            )
            backend = 'rules'
        config = p('config', '').value or os.path.join(
            hands_dir, *(['dex'] if backend == 'dex' else []), f'{hand}.yaml'
        )
        with open(config) as f:
            cfg = yaml.safe_load(f)
        mode = p('mode', '').value or None
        if backend == 'dex':
            from hand_retarget_dex import DexRetargeter

            self.retarget = DexRetargeter(cfg, side, mode)
        else:
            overrides = {}
            if hand == 'yubi':
                overrides['right_finger_joint'] = {
                    'open': YUBI_OPEN[p('yubi_variant', 'lab').value]
                }
            self.retarget = HandRetargeter(cfg, side, mode, overrides)
        self.filter = LowPass(p('alpha', 0.5).value)
        self.timeout = p('timeout_s', 0.3).value
        self.dt = p('time_from_start_s', 0.1).value
        self.floating = p('floating', False).value
        anchor = transform(
            p('anchor_xyz', [0.0, 0.0, 0.0]).value,
            rpy_to_matrix(*p('anchor_rpy', [0.0, 0.0, 0.0]).value),
        )
        self.anchor = anchor
        self.offset = transform(
            p('wrist_offset_xyz', [0.0, 0.0, 0.0]).value,
            rpy_to_matrix(*p('wrist_offset_rpy', [0.0, 0.0, 0.0]).value),
        )
        self.float_filter = LowPass(p('float_alpha', 0.5).value)
        self.last_float = None

        self.cmd_pub = self.create_publisher(
            JointTrajectory,
            p('command_topic', f'hand_{side}_position_controller/joint_trajectory').value,
            10,
        )
        self.float_pub = self.create_publisher(
            Float64MultiArray, p('float_topic', f'hand_{side}_float_controller/commands').value, 10
        )
        self.wrist_pub = self.create_publisher(PoseStamped, '~/wrist_pose', 10)
        self.create_subscription(
            PoseArray, p('input_topic', f'quest/hand/{side}/joints').value, self.on_hand, 10
        )
        self.create_subscription(String, '~/mode', self.on_mode, 10)
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.info = {'side': side, 'hand': hand, 'backend': backend}
        self.state, self.sent = 'waiting', None
        self.create_timer(1.0 / p('status_hz', 2.0).value, lambda: self.publish_status(True))
        self.latest, self.stamp = None, 0.0
        self.tracking = False
        self.create_timer(1.0 / p('rate_hz', 30.0).value, self.tick)
        self.get_logger().info(
            f'{hand} {side} ({backend}): joints {self.retarget.names()} floating={self.floating}'
        )

    def on_mode(self, msg):
        try:
            self.retarget.set_mode(msg.data)
            self.get_logger().info(f'mode {msg.data}')
            self.publish_status()
        except ValueError as e:
            self.get_logger().warn(str(e))

    def on_hand(self, msg):
        if len(msg.poses) != N_JOINTS:
            self.latest = None
            return
        self.latest, self.stamp = msg, time.monotonic()

    def tick(self):
        fresh = self.latest is not None and time.monotonic() - self.stamp < self.timeout
        if fresh != self.tracking:
            self.get_logger().info(
                'tracking' if fresh else 'tracking lost: holding the last command'
            )
            self.tracking = fresh
            self.state = 'tracked' if fresh else 'lost'
            self.publish_status()
            if not fresh:
                self.filter.reset()
                self.float_filter.reset()
        if not fresh:
            return
        msg = self.latest
        pos = np.array([[q.position.x, q.position.y, q.position.z] for q in msg.poses])
        names, q, _ = self.retarget(pos)
        q = self.filter(q)
        traj = JointTrajectory(joint_names=names)
        traj.points = [
            JointTrajectoryPoint(
                positions=[float(v) for v in q],
                time_from_start=Duration(sec=int(self.dt), nanosec=int(self.dt % 1 * 1e9)),
            )
        ]
        self.cmd_pub.publish(traj)

        w = msg.poses[WRIST]
        wrist = transform(
            [w.position.x, w.position.y, w.position.z],
            quat_to_matrix([w.orientation.x, w.orientation.y, w.orientation.z, w.orientation.w]),
        )
        target = wrist @ self.offset
        out = PoseStamped()
        out.header = msg.header
        out.pose.position.x, out.pose.position.y, out.pose.position.z = (
            float(v) for v in target[:3, 3]
        )
        (
            out.pose.orientation.x,
            out.pose.orientation.y,
            out.pose.orientation.z,
            out.pose.orientation.w,
        ) = matrix_to_quat(target[:3, :3])
        self.wrist_pub.publish(out)
        if self.floating:
            j = floating_joints(self.anchor @ target, self.last_float)
            self.last_float = list(self.float_filter(j))
            self.float_pub.publish(Float64MultiArray(data=[float(v) for v in self.last_float]))


    def publish_status(self, heartbeat=False):
        status = {**self.info, 'mode': self.retarget.mode or '', 'state': self.state}
        if heartbeat or status != self.sent:
            self.sent = status
            self.status_pub.publish(String(data=json.dumps(status)))


def main():
    rclpy.init()
    node = HandRetargetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
