"""Teleoperation of the floating rig (robot_name:=yubi_floating), included by sobits_teleop.launch.py: the rig itself
runs like any robot, from yubi_floating_description's sim_minimal.launch.py (simulator:=gz | isaac | mujoco):

  ros2 launch yubi_floating_description sim_minimal.launch.py simulator:=mujoco world_model:=rcw2026_arena \\
      hand:=en02_op robot_coords_x:=1.986 robot_coords_y:=-3.659 robot_coords_Y:=0.7854
  ros2 launch sobits_teleop sobits_teleop.launch.py robot_name:=yubi_floating hand_left_type:=en02_op \\
      hand_right_type:=en02_op \\
      use_sim_time:=true

Everything runs in the namespace yubi_floating (the Quest app profile of the same name):
- hand_retarget per side (hand_retarget: left | right | both; none counts as both, as the rig's sides:=both):
  controller pose + trigger (floating_input:=controller) or the tracked hand (floating_input:=hand); the app switches
  the input at run time.
- head_follow: headset pose -> head_float_* joints.
- the recorder (sobits_vla_rosbag_collection robot_name:=yubi_floating) with record:=true, and quest_record_bridge
  for the app's Record / Save / Discard buttons (task:=<label>).
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

NS = 'yubi_floating'

# (name, default, description): declared by sobits_teleop.launch.py
ARGS = [
    ('floating_input', 'controller', 'yubi_floating: controller (pose + trigger) | hand (hand tracking); the app '
                                     'switches at run time'),
    ('hand_roll', '0', 'yubi_floating hand input: extra gripper roll about the finger axis [deg], left +, right -'),
    ('record', 'false', 'yubi_floating: start the sobits_vla recorder (robot_name yubi_floating)'),
    ('record_directory', '', 'yubi_floating: recorder output (empty: its default)'),
    ('task', 'put the cube on the plate', 'yubi_floating: task label of the recorded episodes'),
]


def launch_setup(context):
    a = dict(context.launch_configurations)
    sides = {'none': ['left', 'right'], 'both': ['left', 'right'], 'left': ['left'], 'right': ['right']}[
        a['hand_retarget']]
    variant = a['yubi_model']
    hand = a['hand_left_type']
    if a['hand_right_type'] != hand or hand == 'none':  # the rig's single hand argument
        raise RuntimeError('yubi_floating: the rig carries one hand on both sides (hand_left_type = hand_right_type, '
                           f"not none); got {hand} / {a['hand_right_type']}")
    sim = a['use_sim_time'] == 'true'
    roll = math.radians(float(a['hand_roll']))
    actions = [
        Node(
            package='sobits_teleop',
            executable='hand_retarget.py',
            name=f'hand_retarget_{s}',
            namespace=NS,
            output='screen',
            parameters=[{
                'hand': hand,
                'side': s,
                'variant': variant,
                'floating': True,
                'input': a['floating_input'],
                'backend': a['hand_retarget_backend'],
                # XR wrist frame: x along the fingers, z out of the back of the hand
                'wrist_offset_rpy': [roll if s == 'left' else -roll, 0.0, 0.0],
                'use_sim_time': sim,
            }],
        )
        for s in sides
    ]
    actions.append(Node(
        package='sobits_teleop',
        executable='head_follow.py',
        namespace=NS,
        output='screen',
        parameters=[{'use_sim_time': sim}],
    ))
    if a['record'] == 'true':
        rec = os.path.join(get_package_share_directory('sobits_vla_rosbag_collection'), 'launch',
                           'rosbag_collection.launch.py')
        actions += [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rec),
                launch_arguments={
                    'robot_name': NS,
                    'use_sim_time': str(sim).lower(),
                    'record_directory': a['record_directory'],
                    # the descriptor's hand groups follow the end effector; one recording folder per end effector
                    'descriptor_args': f'hand={hand} variant={variant}' if hand == 'yubi' else f'hand={hand}',
                }.items(),
            ),
            # The app's Record / Save / Discard buttons (hand tracking has no controller buttons)
            Node(
                package='sobits_teleop',
                executable='quest_record_bridge.py',
                namespace=NS,
                output='screen',
                parameters=[{'task': a['task']}],
            ),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in ARGS]
        + [OpaqueFunction(function=launch_setup)]
    )
