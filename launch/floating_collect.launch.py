"""Teleoperated data collection with floating YUBI grippers in simulation (no robot), Quest.

ros2 launch sobits_teleop floating_collect.launch.py [simulator:=gz] [left:=true right:=true]
    [input:=controller|hand] [record:=true] [world:=<sdf>] [gz_gui:=false] [ros_ip:=127.0.0.1]

Everything runs in the namespace yubi_floating (the Quest app profile of the same name):
- yubi_floating_description: one or two YUBIs on 6 virtual joints each, a head camera on 6 more.
- hand_retarget per side: controller pose + trigger (input:=controller) or the tracked hand
  (input:=hand) -> <side>_float_* joints and the finger; the app's menu switches the input at
  run time (quest/teleop_input). Hand input: with the palms facing each other (thumbs up) the
  YUBIs stand upright facing forward (config/hands/yubi.yaml floating_mount_rpy); hand_roll adds a
  roll about the finger axis (left +, right -).
- head_follow: headset pose -> head_float_* joints; head_camera/color is the first-person view
  (stereo:=true: the left eye, head_camera_right/color the right eye).
- ros_tcp_endpoint for the app; the recorder (sobits_vla_rosbag_collection
  robot_name:=yubi_floating) with record:=true: controller buttons through the gamepad client,
  the app's Record / Save / Discard buttons through quest_record_bridge (task:=<label>).
Poses are in base_footprint = the Quest data frame; the world's table is 0.45-1.05 m ahead of it.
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

NS = 'yubi_floating'
FLOAT = ['x', 'y', 'z', 'roll', 'pitch', 'yaw']
ELP_INFO = 'package://yubi_description/config/elp_fisheye_640x480.yaml'


def controllers_yaml(sides, head, use_sim_time, gain):
    cm = {
        'update_rate': 100,
        'use_sim_time': use_sim_time,
        'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
    }
    params = {}
    for s in sides:
        pos, flt = f'hand_{s}_position_controller', f'hand_{s}_float_controller'
        cm[pos] = {'type': 'joint_trajectory_controller/JointTrajectoryController'}
        cm[flt] = {'type': 'position_controllers/JointGroupPositionController'}
        params[pos] = {
            'joints': [f'{s}_right_finger_joint'],
            'command_interfaces': ['position'],
            'state_interfaces': ['position', 'velocity'],
            'allow_partial_joints_goal': True,
        }
        params[flt] = {'joints': [f'{s}_float_{a}_joint' for a in FLOAT]}
    if head:
        cm['head_float_controller'] = {'type': 'position_controllers/JointGroupPositionController'}
        params['head_float_controller'] = {'joints': [f'head_float_{a}_joint' for a in FLOAT]}
    # /** keys: the controller manager runs in the namespace (gz plugin <ros><namespace>)
    out = {'/**/controller_manager': {'ros__parameters': cm}}
    # gz_ros2_control's position loop: joint velocity = gain * error * update_rate
    out['/**/gz_ros_control'] = {'ros__parameters': {'position_proportional_gain': gain}}
    out.update({f'/**/{k}': {'ros__parameters': v} for k, v in params.items()})
    f = tempfile.NamedTemporaryFile('w', prefix='yubi_floating_', suffix='.yaml', delete=False)
    yaml.safe_dump(out, f)
    f.close()
    return f.name, [n for n in cm if n not in ('update_rate', 'use_sim_time')]


def launch_setup(context):
    a = dict(context.launch_configurations)
    sides = [s for s in ('left', 'right') if a[s] == 'true']
    if not sides:
        raise RuntimeError('left:=false right:=false: no gripper')
    sim = a['simulator'] == 'gz'
    if a['simulator'] not in ('gz', 'mock'):
        raise RuntimeError(
            f'simulator {a["simulator"]!r}: gz | mock (mujoco / isaac: not wired yet)'
        )
    yaml_path, controllers = controllers_yaml(sides, True, sim, float(a['float_gain']))
    desc_share = get_package_share_directory('yubi_floating_description')
    xacro_file = os.path.join(desc_share, 'urdf', 'yubi_floating.urdf.xacro')
    xargs = (
        f' left:={a["left"]} right:={a["right"]} variant:={a["variant"]}'
        f' simulator:={a["simulator"]} namespace:={NS} controllers_yaml:={yaml_path}'
        f' head_stereo:={a["stereo"]} stereo_baseline:={a["stereo_baseline"]}'
    )
    heads = ['head_camera'] + (['head_camera_right'] if a['stereo'] == 'true' else [])
    description = ParameterValue(Command(['xacro ', xacro_file, xargs]), value_type=str)
    world = a['world'] or os.path.join(desc_share, 'worlds', 'table_top.sdf')

    actions = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=NS,
            output='log',
            parameters=[{'robot_description': description, 'use_sim_time': sim}],
        )
    ]
    if sim:
        gz = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        flags = f'-r {world}' if a['gz_gui'] == 'true' else f'-r -s --headless-rendering {world}'
        cams = [f'hand_{s}_camera' for s in sides]
        actions += [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz), launch_arguments={'gz_args': flags}.items()
            ),
            Node(
                package='ros_gz_sim',
                executable='create',
                output='log',
                arguments=['-topic', f'/{NS}/robot_description', '-name', NS],
            ),
            # Wide-angle wrist cameras: image only (camera_info_from_file adds the calibration)
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                namespace=NS,
                output='log',
                arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
                + [f'/{NS}/{h}/color@sensor_msgs/msg/Image[gz.msgs.Image' for h in heads]
                + [f'/{NS}/head_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']
                + [f'/{NS}/{c}/color@sensor_msgs/msg/Image[gz.msgs.Image' for c in cams],
                remappings=[
                    (f'/{NS}/{h}/color', f'/{NS}/{h}/color/image_raw')
                    for h in heads
                ]
                + [
                    (f'/{NS}/head_camera/camera_info', f'/{NS}/head_camera/color/camera_info'),
                ]
                + [(f'/{NS}/{c}/color', f'/{NS}/{c}/color_gz/image_raw') for c in cams],
                parameters=[{'use_sim_time': True}],
            ),
        ]
        actions += [
            Node(
                package='sobit_home_bringup',
                executable='camera_info_from_file.py',
                name=f'{c}_info',
                namespace=NS,
                output='log',
                remappings=[
                    ('image_in', f'/{NS}/{c}/color_gz/image_raw'),
                    ('image', f'/{NS}/{c}/color/image_raw'),
                    ('camera_info', f'/{NS}/{c}/color/camera_info'),
                ],
                parameters=[
                    {
                        'use_sim_time': True,
                        'camera_info_url': ELP_INFO,
                        'frame_id': f'{c}_optical_frame',
                    }
                ],
            )
            for c in cams
        ]
        actions += [
            Node(
                package='image_transport',
                executable='republish',
                name=f'{c}_compressed',
                namespace=NS,
                output='log',
                remappings=[
                    ('in', f'/{NS}/{c}/color/image_raw'),
                    ('out/compressed', f'/{NS}/{c}/color/image_raw/compressed'),
                ],
                # best_effort: the wrist images come best effort from camera_info_from_file
                parameters=[
                    {
                        'use_sim_time': True,
                        'in_transport': 'raw',
                        'out_transport': 'compressed',
                        f'qos_overrides./{NS}/{c}/color/image_raw.subscription.reliability': (
                            'best_effort'
                        ),
                    }
                ],
            )
            for c in heads + cams
        ]
    else:
        actions.append(
            Node(
                package='controller_manager',
                executable='ros2_control_node',
                namespace=NS,
                output='log',
                parameters=[yaml_path],
            )
        )
    actions.append(
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=NS,
            output='screen',
            arguments=controllers
            + ['-c', f'/{NS}/controller_manager', '--controller-manager-timeout', '120'],
            parameters=[{'use_sim_time': sim}],
        )
    )
    roll = math.radians(float(a['hand_roll']))
    for s in sides:
        actions.append(
            Node(
                package='sobits_teleop',
                executable='hand_retarget.py',
                name=f'hand_retarget_{s}',
                namespace=NS,
                output='screen',
                parameters=[
                    {
                        'hand': 'yubi',
                        'side': s,
                        'yubi_variant': a['variant'],
                        'floating': True,
                        'input': a['input'],
                        # XR wrist frame: x along the fingers, z out of the back of the hand
                        'wrist_offset_rpy': [roll if s == 'left' else -roll, 0.0, 0.0],
                        'use_sim_time': sim,
                    }
                ],
            )
        )
    actions.append(
        Node(
            package='sobits_teleop',
            executable='head_follow.py',
            namespace=NS,
            output='screen',
            parameters=[{'use_sim_time': sim}],
        )
    )
    if a['endpoint'] == 'true':
        actions.append(
            Node(
                package='ros_tcp_endpoint',
                executable='default_server_endpoint',
                name='quest_node',
                namespace=NS,
                output='screen',
                parameters=[{'ROS_IP': a['ros_ip']}, {'use_sim_time': sim}],
            )
        )
    if a['record'] == 'true':
        rec = os.path.join(
            get_package_share_directory('sobits_vla_rosbag_collection'),
            'launch',
            'rosbag_collection.launch.py',
        )
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rec),
                launch_arguments={
                    'robot_name': NS,
                    'use_sim_time': str(sim).lower(),
                    'record_directory': a['record_directory'],
                }.items(),
            )
        )
        # The app's Record / Save / Discard buttons (hand tracking has no controller buttons)
        actions.append(
            Node(
                package='sobits_teleop',
                executable='quest_record_bridge.py',
                namespace=NS,
                output='screen',
                parameters=[{'task': a['task']}],
            )
        )
    return actions


def generate_launch_description():
    args = [
        ('simulator', 'gz', 'gz | mock'),
        ('left', 'true', 'left gripper'),
        ('right', 'true', 'right gripper'),
        ('variant', 'lab', 'YUBI build: lab | official'),
        (
            'input',
            'controller',
            'controller (pose + trigger) | hand (hand tracking); app can switch',
        ),
        (
            'hand_roll',
            '0',
            'hand input: extra gripper roll about the finger axis [deg], left +, right - (0: upright'
            ' YUBI with the palms facing each other)',
        ),
        ('world', '', 'Gazebo world (default: yubi_floating_description/worlds/table_top.sdf)'),
        ('gz_gui', 'false', 'Gazebo GUI (false: server only, sensors still render)'),
        ('stereo', 'true', 'stereo head camera: head_camera left eye, head_camera_right right eye'),
        ('stereo_baseline', '0.063', 'stereo eye distance [m]'),
        (
            'float_gain',
            '0.6',
            'gz position loop gain (velocity = gain * error * 100 Hz); 0.6: head 40 ms behind, no'
            ' overshoot (plugin default 0.1: 125 ms)',
        ),
        ('endpoint', 'true', 'start ros_tcp_endpoint for the Quest app'),
        (
            'ros_ip',
            '127.0.0.1',
            'ros_tcp_endpoint listen address (127.0.0.1: Quest over adb reverse; a LAN address'
            ' exposes the unauthenticated endpoint to that network)',
        ),
        ('record', 'true', 'start the sobits_vla recorder (robot_name yubi_floating)'),
        ('record_directory', '', 'recorder output (empty: its default)'),
        ('task', 'put the cube on the plate', 'task label of the recorded episodes'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args]
        + [OpaqueFunction(function=launch_setup)]
    )
