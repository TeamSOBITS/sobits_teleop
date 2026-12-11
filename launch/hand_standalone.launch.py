"""Launch one hand without a robot: EN02-OP or YUBI, fixed or floating, mock / Gazebo / servos.

ros2 launch sobits_teleop hand_standalone.launch.py hand:=en02_op side:=right mount:=floating
    hardware:=mock
retarget:=true starts hand_retarget (Quest hand -> fingers, wrist -> floating mount), backend:=
rules | dex picks its retargeting; fake_hand:=true replaces the Quest with fake_quest_hand (grip
cycle, wrist circle). world = base_footprint of the Quest data. hand_roll:=<deg> rolls the hand about
the finger axis (left +, right -; the floating rig, sobits_teleop.launch.py robot_name:=yubi_floating, uses 0).
Controllers (same names as on SOBIT HOME): hand_<side>_position_controller
(JointTrajectoryController, fingers), hand_<side>_float_controller
(JointGroupPositionController, the 6 virtual joints of mount:=floating).
"""

import math
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

FINGERS = {
    'en02_op': [
        'finger_l_mcp_joint',
        'finger_l_pip_joint',
        'finger_l_dip_joint',
        'finger_c_mcp_joint',
        'finger_c_ip_joint',
        'finger_r_pip_joint',
        'finger_r_dip_joint',
    ],
    'yubi': ['right_finger_joint'],
}
FLOAT = ['x', 'y', 'z', 'roll', 'pitch', 'yaw']


def joint_prefix(hand, side):
    """EN02-OP joints are hand_<side>_finger_*, YUBI joints <side>_*."""
    return f'hand_{side}' if hand == 'en02_op' else side


def controllers_yaml(hand, side, floating, use_sim_time):
    p = joint_prefix(hand, side)
    pos, flt = f'hand_{side}_position_controller', f'hand_{side}_float_controller'
    cm = {
        'update_rate': 100,
        'use_sim_time': use_sim_time,
        'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
        pos: {'type': 'joint_trajectory_controller/JointTrajectoryController'},
    }
    params = {
        'controller_manager': {'ros__parameters': cm},
        pos: {
            'ros__parameters': {
                'joints': [f'{p}_{j}' for j in FINGERS[hand]],
                'command_interfaces': ['position'],
                'state_interfaces': ['position', 'velocity'],
                'allow_partial_joints_goal': True,
            }
        },
    }
    if floating:
        cm[flt] = {'type': 'position_controllers/JointGroupPositionController'}
        params[flt] = {'ros__parameters': {'joints': [f'{p}_float_{a}_joint' for a in FLOAT]}}
    f = tempfile.NamedTemporaryFile('w', prefix=f'hand_{side}_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, f)
    f.close()
    return f.name, [n for n in cm if n not in ('update_rate', 'use_sim_time')]


def launch_setup(context):
    a = {
        k: context.launch_configurations[k]
        for k in (
            'hand',
            'side',
            'mount',
            'hardware',
            'variant',
            'port',
            'rviz',
            'gz_gui',
            'retarget',
            'fake_hand',
            'world',
            'backend',
            'hand_roll',
            'fake_palm',
        )
    }
    sim = a['hardware'] == 'gz'
    if a['hand'] == 'yubi' and a['hardware'] == 'dynamixel':
        raise RuntimeError('YUBI servo hardware is not wired yet: use hardware:=mock or gz')
    yaml_path, controllers = controllers_yaml(a['hand'], a['side'], a['mount'] == 'floating', sim)
    pkg = 'en02_op_description' if a['hand'] == 'en02_op' else 'yubi_description'
    xacro_file = os.path.join(
        get_package_share_directory(pkg), 'urdf', f'{a["hand"]}_standalone.urdf.xacro'
    )
    xargs = f' side:={a["side"]} mount:={a["mount"]} hardware:={a["hardware"]}'
    xargs += f' controllers_yaml:={yaml_path}'
    xargs += f' port:={a["port"]}' if a['hand'] == 'en02_op' else f' variant:={a["variant"]}'
    description = ParameterValue(Command(['xacro ', xacro_file, xargs]), value_type=str)

    actions = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': description, 'use_sim_time': sim}],
        )
    ]
    if sim:
        gz = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        # headless: server only, sensors (cameras in the world) still render through EGL
        flags = (
            f'-r {a["world"]}'
            if a['gz_gui'] == 'true'
            else f'-r -s --headless-rendering {a["world"]}'
        )
        actions += [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz), launch_arguments={'gz_args': flags}.items()
            ),
            Node(
                package='ros_gz_sim',
                executable='create',
                output='screen',
                arguments=[
                    '-topic',
                    'robot_description',
                    '-name',
                    f'{a["hand"]}_{a["side"]}',
                    '-z',
                    '0.0',
                ],
            ),
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            ),
        ]
    else:
        actions.append(
            Node(
                package='controller_manager',
                executable='ros2_control_node',
                output='screen',
                parameters=[yaml_path],
            )
        )
    actions.append(
        Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=controllers + ['--controller-manager-timeout', '60'],
            parameters=[{'use_sim_time': sim}],
        )
    )
    roll = math.radians(float(a['hand_roll']))
    if a['retarget'] == 'true':
        actions.append(
            Node(
                package='sobits_teleop',
                executable='hand_retarget.py',
                output='screen',
                parameters=[
                    {
                        'hand': a['hand'],
                        'side': a['side'],
                        'yubi_variant': a['variant'],
                        'backend': a['backend'],
                        'floating': a['mount'] == 'floating',
                        'wrist_offset_rpy': [roll if a['side'] == 'left' else -roll, 0.0, 0.0],
                        'use_sim_time': sim,
                    }
                ],
            )
        )
    if a['fake_hand'] == 'true':
        actions.append(
            Node(
                package='sobits_teleop',
                executable='fake_quest_hand.py',
                output='screen',
                parameters=[{'side': a['side'], 'palm': a['fake_palm'], 'use_sim_time': sim}],
            )
        )
    if a['rviz'] == 'true':
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                arguments=['-f', 'world'],
                parameters=[{'use_sim_time': sim}],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('hand', default_value='en02_op', choices=['en02_op', 'yubi']),
            DeclareLaunchArgument('side', default_value='right', choices=['left', 'right']),
            DeclareLaunchArgument('mount', default_value='fixed', choices=['fixed', 'floating']),
            DeclareLaunchArgument(
                'hardware', default_value='mock', choices=['mock', 'gz', 'dynamixel']
            ),
            DeclareLaunchArgument(
                'variant',
                default_value='lab',
                choices=['default', 'lab', 'official'],
                description='YUBI build',
            ),
            DeclareLaunchArgument(
                'port', default_value='/dev/ttyUSB4', description='EN02-OP Dynamixel port'
            ),
            DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('gz_gui', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument(
                'world', default_value='empty.sdf', description='gz world (hardware:=gz)'
            ),
            DeclareLaunchArgument('retarget', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('fake_hand', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument(
                'fake_palm',
                default_value='down',
                choices=['down', 'in'],
                description='fake_hand: palm down or facing the other hand (thumb up, as when collecting)',
            ),
            DeclareLaunchArgument(
                'hand_roll',
                default_value='0',
                description='retarget: roll about the finger axis [deg], left +, right -',
            ),
            DeclareLaunchArgument(
                'backend',
                default_value='rules',
                choices=['rules', 'dex'],
                description='hand_retarget backend: rules (angle / pinch maps) | dex (DexPilot)',
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
