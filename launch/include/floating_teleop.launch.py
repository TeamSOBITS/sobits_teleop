"""Teleoperation of a floating rig, included by sobits_teleop.launch.py; the rig itself runs like any robot:

  robot_name:=floating_ee   the hand package's rig (<hand>_description sim_minimal.launch.py; each hand root and the
                            head camera follow pose targets through the simulator's pose drive):
  ros2 launch en02_op_description sim_minimal.launch.py simulator:=mujoco world_model:=rcw2026_arena \\
      robot_coords_x:=1.986 robot_coords_y:=-3.659 robot_coords_Y:=0.7854
  ros2 launch sobits_teleop sobits_teleop.launch.py robot_name:=floating_ee hand_left_type:=en02_op \\
      hand_right_type:=en02_op use_sim_time:=true

  robot_name:=yubi_floating yubi_floating_description's rig on virtual joints (until that package is removed).

Everything runs in the namespace robot_name (the Quest app profile of the same name):
- hand_retarget per side (hand_retarget: left | right | both; none counts as both, as the rig's sides:=both):
  controller pose + trigger (floating_input:=controller) or the tracked hand (floating_input:=hand); the app switches
  the input at run time.
- head_follow: headset pose -> the head camera (floating_ee: head_camera/pose_target; yubi_floating: head_float_*).
- the recorder (sobits_vla_rosbag_collection robot_name:=<hand>_floating for floating_ee, its collection config per
  hand; yubi_floating: robot_name:=yubi_floating) with record:=true, and quest_record_bridge
  for the app's Record / Save / Discard buttons (task:=<label>).
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

POSE_DRIVE = 'floating_ee'  # the rig whose hands follow pose targets

# (name, default, description): declared by sobits_teleop.launch.py
ARGS = [
    ('floating_input', 'controller', 'floating rigs: controller (pose + trigger) | hand (hand tracking); the app '
                                     'switches at run time'),
    ('hand_roll', '0', 'floating rigs, hand input: extra gripper roll about the finger axis [deg], left +, right -'),
    ('record', 'false', 'floating rigs: start the sobits_vla recorder'),
    ('record_directory', '', 'floating rigs: recorder output (empty: its default)'),
    ('task', 'put the cube on the plate', 'floating rigs: task label of the recorded episodes'),
]


def launch_setup(context):
    a = dict(context.launch_configurations)
    ns = a['robot_name']
    pose_drive = ns == POSE_DRIVE
    sides = {'none': ['left', 'right'], 'both': ['left', 'right'], 'left': ['left'], 'right': ['right']}[
        a['hand_retarget']]
    variant = a['yubi_model']
    hands = {s: a[f'hand_{s}_type'] for s in ('left', 'right')}
    present = {h for h in hands.values() if h != 'none'}
    # one hand type per rig (each hand package has its own); floating_ee may leave one side out
    if len(present) != 1 or (not pose_drive and 'none' in hands.values()):
        raise RuntimeError(f'{ns}: the rig carries one hand type (hand_left_type = hand_right_type'
                           f"{', or none on one side' if pose_drive else ', not none'}); got "
                           f"{hands['left']} / {hands['right']}")
    hand = present.pop()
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
                'pose_topic': f'hand_{s}/pose_target' if pose_drive else '',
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
        parameters=[{'use_sim_time': sim, 'pose_topic': 'head_camera/pose_target' if pose_drive else ''}],
    ))
    if a['record'] == 'true':
        rec = os.path.join(get_package_share_directory('sobits_vla_rosbag_collection'), 'launch',
                           'rosbag_collection.launch.py')
        actions += [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rec),
                launch_arguments={
                    # floating_ee: the collection config of its hand (collection_config_<hand>_floating.yaml)
                    'robot_name': f'{hand}_floating' if pose_drive else ns,
                    'use_sim_time': str(sim).lower(),
                    'record_directory': a['record_directory'],
                    # the descriptor's hand groups follow the end effector; one recording folder per end effector
                    'descriptor_args': (' '.join(f'hand_{s}_type={h}' for s, h in hands.items()) if pose_drive
                                        else f'hand={hand} variant={variant}' if hand == 'yubi' else f'hand={hand}'),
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
