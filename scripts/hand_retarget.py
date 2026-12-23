#!/usr/bin/env python3
"""Quest hand tracking -> EN02-OP / YUBI joints, and optionally the wrist -> a floating hand.

Subscribes  <input_topic> (geometry_msgs/PoseArray): 26 XR Hands joint poses of one hand (Unity
            QuestHandPublisher, FLU, frame base_footprint); fewer poses = hand not tracked.
            ~/mode (std_msgs/String): EN02-OP 3finger | 2finger.
            ~/input and <input_select_topic> (std_msgs/String): hand | controller (Quest menu).
            input:=controller: /tf <base_frame> -> <controller_frame> (the Quest controller pose)
            moves the hand; the fingers are left to sobits_teleop's Joy mapping (as on SOBIT HOME).
Publishes   <command_topic> (trajectory_msgs/JointTrajectory, hand input only): finger targets for
            hand_<side>_position_controller.
            <pose_topic> (geometry_msgs/PoseStamped, floating:=true, pose_topic set): the
            hand root's pose target in base_frame (<hand>_floating rigs: the simulator's pose drive), else
            <float_topic> (std_msgs/Float64MultiArray): x y z roll pitch yaw of the floating mount
            (hand_standalone.launch.py mount:=floating, virtual joints).
            ~/wrist_pose (geometry_msgs/PoseStamped): hand mount target in the input frame
            (anchor not applied).
            ~/status (std_msgs/String, JSON, on change and at status_hz): side, hand, backend,
            mode (hand input only), input, state = waiting (no hand yet) | tracked | lost (holding the last command).
Backends (param backend): rules (hand_retarget_core, angle / pinch maps) | dex
(hand_retarget_dex, DexPilot; multi-finger hands only, others fall back to rules).
Holds the last command while tracking is lost (no message for timeout_s or an untracked message).
"""

import json
import os
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseArray, PoseStamped
from hand_retarget_core import (
    floating_joints,
    HandRetargeter,
    LowPass,
    matrix_to_quat,
    N_JOINTS,
    pose_msg,
    PoseFilter,
    quat_to_matrix,
    rpy_to_matrix,
    transform,
    WRIST,
)
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml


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
        # The hand's build (yubi: lab | official) replaces joint values (config variants)
        with open(os.path.join(hands_dir, f'{hand}.yaml')) as f:
            rules_cfg = yaml.safe_load(f)
        overrides = (rules_cfg.get('variants') or {}).get(p('variant', 'lab').value) or {}
        if backend != 'dex':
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
        # floating: the hand's mount frame in the operator's wrist frame (hand config), after wrist_offset
        zero = [0.0, 0.0, 0.0]
        align_rpy = rules_cfg.get('floating_mount_rpy', {}).get(side, zero) if self.floating else zero
        align_xyz = rules_cfg.get('floating_mount_xyz', {}).get(side, zero) if self.floating else zero
        # floating_inward_deg: the hand tilted about the wrist y axis, fingers toward the palm (inward with the palms
        # facing each other), before the mount offset
        # floating_outward_m: shifted out of the back of the hand (outward with the palms facing each other)
        inward = np.radians(rules_cfg.get('floating_inward_deg', 0.0)) if self.floating else 0.0
        outward = rules_cfg.get('floating_outward_m', 0.0) if self.floating else 0.0
        self.offset = transform(
            p('wrist_offset_xyz', zero).value,
            rpy_to_matrix(*p('wrist_offset_rpy', zero).value),
        ) @ transform([0.0, 0.0, outward], rpy_to_matrix(0.0, inward, 0.0)) @ transform(
            align_xyz, rpy_to_matrix(*align_rpy))
        float_alpha = p('float_alpha', 0.5).value
        self.float_filter = LowPass(float_alpha)
        self.pose_filter = PoseFilter(float_alpha)
        self.last_float = None
        self.pose_topic = p('pose_topic', '').value
        self.input = p('input', 'hand').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.controller_frame = p('controller_frame', f'{side}_controller_odom').value
        # floating_controller_rpy (hand config): the hand on a held controller, e.g. pitched to face forward
        ctl_rpy = rules_cfg.get('floating_controller_rpy', zero) if self.floating else zero
        self.controller_offset = transform(
            p('controller_offset_xyz', [0.0, 0.0, 0.0]).value,
            rpy_to_matrix(*p('controller_offset_rpy', [0.0, 0.0, 0.0]).value),
        ) @ transform(zero, rpy_to_matrix(*ctl_rpy))
        self.controller, self.controller_stamp = None, 0.0

        self.cmd_pub = self.create_publisher(
            JointTrajectory,
            p('command_topic', f'hand_{side}_position_controller/joint_trajectory').value,
            10,
        )
        if self.pose_topic:
            self.pose_pub = self.create_publisher(PoseStamped, self.pose_topic, 10)
        else:
            self.float_pub = self.create_publisher(
                Float64MultiArray, p('float_topic', f'hand_{side}_float_controller/commands').value, 10
            )
        self.wrist_pub = self.create_publisher(PoseStamped, '~/wrist_pose', 10)
        self.create_subscription(
            PoseArray, p('input_topic', f'quest/hand/{side}/joints').value, self.on_hand, 10
        )
        self.create_subscription(String, '~/mode', self.on_mode, 10)
        self.create_subscription(String, '~/input', self.on_input, 10)
        self.create_subscription(
            String, p('input_select_topic', 'quest/teleop_input').value, self.on_input, 10
        )
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.info = {'side': side, 'hand': hand, 'backend': backend}
        if self.input not in ('hand', 'controller'):
            raise ValueError(f'input must be hand or controller, got {self.input!r}')
        self.state, self.sent = 'waiting', None
        self.create_timer(1.0 / p('status_hz', 2.0).value, lambda: self.publish_status(True))
        self.latest, self.stamp = None, 0.0
        self.tracking = False
        self.create_timer(1.0 / p('rate_hz', 30.0).value, self.tick)
        self.get_logger().info(
            f'{hand} {side} ({backend}): joints {self.retarget.names()} floating={self.floating}'
            f' input={self.input}'
        )

    def on_input(self, msg):
        if msg.data not in ('hand', 'controller'):
            self.get_logger().warn(f'input must be hand or controller, got {msg.data!r}')
            return
        if msg.data != self.input:
            self.get_logger().info(f'input {msg.data}')
            self.input = msg.data
            self.filter.reset()
            self.float_filter.reset()
            self.publish_status()

    def on_tf(self, msg):
        for t in msg.transforms:
            if t.child_frame_id == self.controller_frame and t.header.frame_id == self.base_frame:
                r, q = t.transform.translation, t.transform.rotation
                self.controller = transform([r.x, r.y, r.z], quat_to_matrix([q.x, q.y, q.z, q.w]))
                self.controller_stamp = time.monotonic()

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
        now = time.monotonic()
        if self.input == 'controller':
            fresh = self.controller is not None and now - self.controller_stamp < self.timeout
        else:
            fresh = self.latest is not None and now - self.stamp < self.timeout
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
                self.pose_filter.reset()
        if not fresh:
            return
        if self.input == 'controller':   # fingers: sobits_teleop (Joy), not retargeted
            target, frame = self.controller @ self.controller_offset, self.base_frame
        else:
            msg = self.latest
            pos = np.array([[v.position.x, v.position.y, v.position.z] for v in msg.poses])
            names, q, _ = self.retarget(pos)
            w = msg.poses[WRIST]
            o = w.orientation
            wrist = transform(
                [w.position.x, w.position.y, w.position.z], quat_to_matrix([o.x, o.y, o.z, o.w])
            )
            target, frame = wrist @ self.offset, msg.header.frame_id
            q = self.filter(q)
            traj = JointTrajectory(joint_names=names)
            traj.points = [
                JointTrajectoryPoint(
                    positions=[float(v) for v in q],
                    time_from_start=Duration(sec=int(self.dt), nanosec=int(self.dt % 1 * 1e9)),
                )
            ]
            self.cmd_pub.publish(traj)

        out = PoseStamped()
        out.header.frame_id = frame
        out.header.stamp = self.get_clock().now().to_msg()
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
        if self.floating and self.pose_topic:
            pos, quat = self.pose_filter(self.anchor @ target)
            self.pose_pub.publish(pose_msg(pos, quat, self.base_frame, out.header.stamp))
        elif self.floating:
            j = floating_joints(self.anchor @ target, self.last_float)
            self.last_float = list(self.float_filter(j))
            self.float_pub.publish(Float64MultiArray(data=[float(v) for v in self.last_float]))

    def publish_status(self, heartbeat=False):
        status = {
            **self.info,
            'mode': (self.retarget.mode or '') if self.input == 'hand' else '',   # controller: Joy presets
            'input': self.input,
            'state': self.state,
        }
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
