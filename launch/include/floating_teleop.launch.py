"""Teleoperation of a floating rig, included by sobits_teleop.launch.py; the rig itself runs like any robot.

robot_name:=<hand>_floating (en02_op_floating, yubi_floating) is the hand package's rig (<hand>_description
sim_minimal.launch.py; each hand root and the head camera follow pose targets through the simulator's pose drive):
  ros2 launch en02_op_description sim_minimal.launch.py simulator:=mujoco world_model:=rcw2026_arena \\
      robot_coords_x:=1.986 robot_coords_y:=-3.659 robot_coords_Y:=0.7854
  ros2 launch sobits_teleop sobits_teleop.launch.py robot_name:=en02_op_floating hand_left_type:=en02_op \\
      hand_right_type:=en02_op use_sim_time:=true

Everything runs in the namespace robot_name (the Quest app profile of the same namespace):
- hand_retarget per side (hand_retarget: left | right | both; none counts as both, as the rig's sides:=both):
  the controller pose (floating_input:=controller) or the tracked hand with its fingers (floating_input:=hand);
  the app switches the input at run time. With the controller the fingers follow SOBIT HOME's buttons
  (sobits_teleop node, config/floating/quest.yaml: trigger + stick grip blend, toggle, mode gear, initial pose).
- head_follow: headset pose -> the head camera (head_camera/pose_target).
- the recorder (sobits_vla_rosbag_collection robot_name:=<hand>_floating, the hand's collection config) with
  record:=true, and quest_record_bridge
  for the app's Record / Save / Discard buttons (task:=<label>).
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

SUFFIX = '_floating'  # robot_name = <hand>_floating

# (name, default, description): declared by sobits_teleop.launch.py
ARGS = [
    ('floating_input', 'controller', "floating rigs: controller (pose; fingers by SOBIT HOME's buttons) | hand "
                                     '(hand tracking); the app switches at run time'),
    ('hand_roll', '0', 'floating rigs, hand input: extra gripper roll about the finger axis [deg], left +, right -'),
    ('record', 'false', 'floating rigs: start the sobits_vla recorder'),
    ('record_directory', '', 'floating rigs: recorder output (empty: its default)'),
    ('task', 'put the cube on the plate', 'floating rigs: task label of the recorded episodes'),
]


def launch_setup(context):
    a = dict(context.launch_configurations)
    ns = a['robot_name']
    sides = {'none': ['left', 'right'], 'both': ['left', 'right'], 'left': ['left'], 'right': ['right']}[
        a['hand_retarget']]
    variant = a['yubi_model']
    hands = {s: a[f'hand_{s}_type'] for s in ('left', 'right')}
    present = {h for h in hands.values() if h != 'none'}
    # the rig's hand (each hand package has its own rig); a side may be none
    hand = ns[:-len(SUFFIX)]
    if present != {hand}:
        raise RuntimeError(f'{ns}: carries {hand} hands (hand_left_type / hand_right_type = {hand}, or none on one '
                           f"side); got {hands['left']} / {hands['right']}")
    sides = [s for s in sides if hands[s] != 'none']
    sim = a['use_sim_time'] == 'true'
    roll = math.radians(float(a['hand_roll']))
    actions = [
        Node(
            package='sobits_teleop',
            executable='hand_retarget.py',
            name=f'hand_retarget_{s}',
            namespace=ns,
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
                'pose_topic': f'hand_{s}/pose_target',
                'use_sim_time': sim,
            }],
        )
        for s in sides
    ]
    actions.append(Node(
        package='sobits_teleop',
        executable='head_follow.py',
        namespace=ns,
        output='screen',
        parameters=[{'use_sim_time': sim, 'pose_topic': 'head_camera/pose_target'}],
    ))
    if a['record'] == 'true':
        rec = os.path.join(get_package_share_directory('sobits_vla_rosbag_collection'), 'launch',
                           'rosbag_collection.launch.py')
        actions += [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rec),
                launch_arguments={
                    # the collection config of the rig (collection_config_<hand>_floating.yaml)
                    'robot_name': ns,
                    'use_sim_time': str(sim).lower(),
                    'record_directory': a['record_directory'],
                    # the descriptor's hand groups follow the end effector; one recording folder per end effector
                    'descriptor_args': ' '.join(f'hand_{s}_type={h}' for s, h in hands.items()),
                }.items(),
            ),
            # The app's Record / Save / Discard buttons (hand tracking has no controller buttons)
            Node(
                package='sobits_teleop',
                executable='quest_record_bridge.py',
                namespace=ns,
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
