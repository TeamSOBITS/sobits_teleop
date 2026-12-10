"""Teleoperated data collection with floating grippers in simulation (no robot), Quest.

ros2 launch sobits_teleop floating_collect.launch.py [simulator:=gz|mujoco|isaac|mock] [hand:=yubi|en02_op]
    [left:=true right:=true] [input:=controller|hand] [record:=true] [world:=<sdf>|<world layout>]
    [robot_coords_x:=0 robot_coords_y:=0 robot_coords_Y:=0] [gz_gui:=false] [ros_ip:=127.0.0.1]

world: empty = yubi_floating_description's table_top.sdf (gz only); a sobits_sim_worlds world layout
(e.g. rcw2026_arena) in every simulator; an .sdf path in gz. robot_coords_*: where base_footprint (the
Quest data frame) stands in the world. mujoco / isaac load the exported robot
<asset_root>/{mjcf,usd}/robots/yubi_floating_<lab|official|en02_op> (urdf2usd_ros config yubi_floating;
sobits_sim_worlds import_robot_assets.py); isaac needs the Isaac Sim runner on the host
(urdf2usd_ros scripts/isaac_sim.sh). The stereo head camera is gz only.

Everything runs in the namespace yubi_floating (the Quest app profile of the same name):
- yubi_floating_description: one or two grippers (YUBI or EN02-OP) on 6 virtual joints each, a head
  camera on 6 more.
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
from sobits_sim_worlds import sim_launch as sl
import yaml

NS = 'yubi_floating'
SIMULATORS = ('gz', 'mujoco', 'isaac', 'mock')
FINGERS = {
    'yubi': ['{s}_right_finger_joint'],
    'en02_op': ['hand_{s}_finger_' + j + '_joint' for j in ('l_mcp', 'l_pip', 'l_dip', 'c_mcp', 'c_ip', 'r_pip', 'r_dip')],
}
FLOAT = ['x', 'y', 'z', 'roll', 'pitch', 'yaw']
ELP_INFO = 'package://yubi_description/config/elp_fisheye_640x480.yaml'


def controllers_yaml(sides, head, use_sim_time, gain, hand):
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
            'joints': [j.format(s=s) for j in FINGERS[hand]],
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
    simulator, hand = a['simulator'], a['hand']
    if simulator not in SIMULATORS:
        raise RuntimeError(f'simulator {simulator!r}: ' + ' | '.join(SIMULATORS))
    if hand not in FINGERS:
        raise RuntimeError(f'hand {hand!r}: ' + ' | '.join(FINGERS))
    sim = simulator != 'mock'
    tag = a['variant'] if hand == 'yubi' else 'en02_op'
    world = a['world']
    layout_world = bool(world) and not world.endswith('.sdf')
    if simulator in ('mujoco', 'isaac') and not layout_world:
        raise RuntimeError(f'simulator:={simulator} needs world:=<sobits_sim_worlds world layout>, e.g. rcw2026_arena')
    # sobits_sim_worlds' launch helpers read these launch configurations
    context.launch_configurations.update({'world_model': world, 'robot_name': NS, 'robot_id': '0'})
    pose = sl.pose(context)
    stereo = a['stereo'] == 'true' and simulator == 'gz'
    yaml_path, controllers = controllers_yaml(sides, True, sim, float(a['float_gain']), hand)
    desc_share = get_package_share_directory('yubi_floating_description')
    xacro_file = os.path.join(desc_share, 'urdf', 'yubi_floating.urdf.xacro')
    scene = ''
    if simulator == 'mujoco':
        root = sl.asset_root(context, 'mjcf')
        world_path = sl.world_asset(context, root, 'mjcf')
        robot_xml = os.path.join(root, 'mjcf', 'robots', f'{NS}_{tag}', f'{NS}_{tag}.xml')
        sl.require_files(world_path, robot_xml, what='MuJoCo asset')
        scene = sl._mujoco_scene.write(world_path, robot_xml, pose, name=NS, objects=[],
                                       models_dir=os.path.join(root, 'mjcf', 'models'))
    xargs = (
        f' left:={a["left"]} right:={a["right"]} hand:={hand} variant:={a["variant"]}'
        f' simulator:={simulator} namespace:={NS} controllers_yaml:={yaml_path}'
        f' head_stereo:={str(stereo).lower()} stereo_baseline:={a["stereo_baseline"]}'
        f' mujoco_model:={scene} mujoco_headless:=true'
    )
    heads = ['head_camera'] + (['head_camera_right'] if stereo else [])
    cams = [f'hand_{s}_camera' for s in sides] if hand == 'yubi' else []
    description = ParameterValue(Command(['xacro ', xacro_file, xargs]), value_type=str)

    actions = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=NS,
            output='log',
            parameters=[{'robot_description': description, 'use_sim_time': sim}],
        )
    ]
    if simulator == 'gz':
        if layout_world:
            world_launch = sl.include('sobits_sim_worlds', 'world.launch.py', {
                'world': world, 'closed': 'false', 'task': '', 'paused': 'false', 'world_args': '',
                'headless': 'false' if a['gz_gui'] == 'true' else 'true',
            })
        else:
            gz = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
            sdf = world or os.path.join(desc_share, 'worlds', 'table_top.sdf')
            flags = f'-r {sdf}' if a['gz_gui'] == 'true' else f'-r -s --headless-rendering {sdf}'
            world_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz), launch_arguments={'gz_args': flags}.items()
            )
        actions += [
            world_launch,
            Node(
                package='ros_gz_sim',
                executable='create',
                output='log',
                arguments=['-topic', f'/{NS}/robot_description', '-name', NS]
                + [v for k, p in zip(('-x', '-y', '-z', '-Y'), pose) for v in (k, p)],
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
    elif simulator == 'mujoco':
        # mujoco_ros2_control hosts MuJoCo (the scene: world + robot) and the controller_manager, publishes /clock
        frames = {'head_camera': 'head_camera_color_optical_frame'}
        frames.update({c: f'{c}_optical_frame' for c in cams})
        plugins = {'cameras': {'type': 'mujoco_ros2_control_plugins/CameraPlugin', 'camera_publish_rate': 30.0}}
        for c, frame in frames.items():
            plugins['cameras'][c] = {
                'frame_name': frame,
                'info_topic': f'/{NS}/{c}/color/camera_info',
                'image_topic': f'/{NS}/{c}/color/image_raw',
                'depth_topic': f'/{NS}/{c}/depth/image_float',
                'policy': 'streaming',
            }
        actions.append(
            Node(
                package='mujoco_ros2_control',
                executable='ros2_control_node',
                name='controller_manager',
                namespace=NS,
                output='log',
                parameters=[yaml_path, {'use_sim_time': True}, {'mujoco_plugins': plugins}],
                remappings=[('controller_manager/robot_description', 'robot_description')],
            )
        )
    elif simulator == 'mock':
        actions.append(
            Node(
                package='controller_manager',
                executable='ros2_control_node',
                namespace=NS,
                output='log',
                parameters=[yaml_path],
            )
        )
    if sim:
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
    # Isaac hosts the controller_manager with the controllers of the exported USD (its _ros2_control.yaml)
    timeout = ['--controller-manager-timeout', '120'] + (['--switch-timeout', '30'] if simulator == 'isaac' else [])
    actions.append(
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=NS,
            output='screen',
            arguments=controllers + ['-c', f'/{NS}/controller_manager'] + timeout,
            # Isaac's host-side controller_manager can't open the container's launch params file the spawner forwards
            parameters=[] if simulator == 'isaac' else [{'use_sim_time': sim}],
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
                        'hand': hand,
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
    if simulator == 'isaac':
        # Isaac Sim on the host: load the world, spawn the robot USD at the pose, play; then the ROS side
        root = sl.asset_root(context, 'usd')
        world_path = sl.world_asset(context, root, 'usd')
        usd = os.path.join(root, 'usd', 'robots', f'{NS}_{tag}', f'{NS}_{tag}.usd')
        sl.require_files(world_path, usd, what='Isaac asset')
        bringup = sl.isaac_sim_control(
            'bringup', NS, usd, '--pose', *pose, '--allow-renaming',
            '--wait-timeout', a['wait_timeout'], '--world', world_path)
        return [bringup, sl._then(bringup, actions, 'bringup')]
    return actions


def generate_launch_description():
    args = [
        ('simulator', 'gz', 'gz | mujoco | isaac | mock'),
        ('hand', 'yubi', 'gripper: yubi | en02_op'),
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
        (
            'world',
            '',
            'sobits_sim_worlds world layout (e.g. rcw2026_arena, every simulator) or a Gazebo .sdf;'
            ' empty: yubi_floating_description/worlds/table_top.sdf (gz)',
        ),
        ('robot_coords_x', '0.0', 'base_footprint (Quest data frame) in the world: x [m]'),
        ('robot_coords_y', '0.0', 'base_footprint in the world: y [m]'),
        ('robot_coords_z', '0.0', 'base_footprint in the world: z [m]'),
        ('robot_coords_Y', '0.0', 'base_footprint in the world: yaw [rad]'),
        ('world_closed', 'false', 'closed variant of the arena (walls + ceiling)'),
        ('world_task', '', 'mujoco / isaac: task whose objects the world starts with (sobits_sim_worlds)'),
        ('asset_root', '', 'mujoco / isaac: directory holding usd/ and mjcf/ (empty: sobits_sim_worlds export/)'),
        ('wait_timeout', '120', 'isaac: seconds to wait for the Isaac Sim runner'),
        ('gz_gui', 'false', 'Gazebo GUI (false: server only, sensors still render)'),
        ('stereo', 'true', 'gz: stereo head camera, head_camera left eye, head_camera_right right eye'),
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
