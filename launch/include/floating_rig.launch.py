"""Floating grippers (YUBI or EN02-OP) and a head camera, no robot, spawned into a running simulator for teleoperated
data collection; included by sobits_teleop.launch.py for robot_name:=yubi_floating.

Start the world first, then teleop spawns the rig into it and removes it again when stopped:

  ros2 launch sobits_sim_worlds sim_world.launch.py simulator:=mujoco world:=rcw2026_arena
  ros2 launch sobits_teleop sobits_teleop.launch.py robot_name:=yubi_floating simulator:=mujoco \\
      hand_retarget_hand:=en02_op robot_coords_x:=1.986 robot_coords_y:=-3.659 robot_coords_Y:=0.7854

simulator:=mock needs no world. Spawning per simulator:
- gz: ros_gz_sim create from robot_description; camera bridges (the world bridges /clock).
- mujoco: sim_entity.py -> mujoco_sim_server spawn_entity with the exported robot MJCF
  (<asset_root>/mjcf/robots/yubi_floating_<lab|official|en02_op>); the controller_manager runs here with
  mujoco_ros2_control/MujocoRemoteSystem; the server renders the cameras.
- isaac: isaac_sim_control bringup of the exported USD into the loaded stage (stop, spawn, play); Isaac hosts the
  controller_manager.
The rig is deleted from the simulator on exit (sim_entity.py).

Everything runs in the namespace yubi_floating (the Quest app profile of the same name):
- yubi_floating_description: one or two grippers (hand_retarget_hand, yubi_model) on 6 virtual joints each, a
  head camera on 6 more; base_footprint is the Quest data frame, placed in the world at robot_coords_* by the
  URDF's world joint (robot_state_publisher publishes world -> base_footprint).
- hand_retarget per side (hand_retarget: left | right | both; none counts as both): controller pose + trigger
  (floating_input:=controller) or the tracked hand (floating_input:=hand); the app switches the input at run time.
- head_follow: headset pose -> head_float_* joints; head_camera/color is the first-person view (gz stereo:=true:
  the left eye, head_camera_right/color the right eye).
- the recorder (sobits_vla_rosbag_collection robot_name:=yubi_floating) with record:=true, and quest_record_bridge
  for the app's Record / Save / Discard buttons (task:=<label>).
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
HEAD_FRAME = 'head_camera_color_optical_frame'

# (name, default, description): declared by sobits_teleop.launch.py
ARGS = [
    ('simulator', 'gz', 'yubi_floating: simulator the world runs in, gz | mujoco | isaac | mock (no world)'),
    ('floating_input', 'controller', 'yubi_floating: controller (pose + trigger) | hand (hand tracking); the app '
                                     'switches at run time'),
    ('hand_roll', '0', 'yubi_floating hand input: extra gripper roll about the finger axis [deg], left +, right -'),
    ('robot_coords_x', '0.0', 'yubi_floating: base_footprint (Quest data frame) in the world, x [m]'),
    ('robot_coords_y', '0.0', 'yubi_floating: base_footprint in the world, y [m]'),
    ('robot_coords_z', '0.0', 'yubi_floating: base_footprint in the world, z [m]'),
    ('robot_coords_Y', '0.0', 'yubi_floating: base_footprint in the world, yaw [rad]'),
    ('asset_root', '', 'yubi_floating mujoco / isaac: directory holding mjcf/ and usd/ (empty: sobits_sim_worlds '
                       'export/)'),
    ('wait_timeout', '120', 'yubi_floating isaac: seconds to wait for the Isaac Sim runner'),
    ('stereo', 'true', 'yubi_floating gz: stereo head camera (head_camera left eye, head_camera_right right eye)'),
    ('stereo_baseline', '0.063', 'yubi_floating: stereo eye distance [m]'),
    ('float_gain', '0.6', 'yubi_floating gz: position loop gain (velocity = gain * error * 100 Hz)'),
    ('record', 'false', 'yubi_floating: start the sobits_vla recorder (robot_name yubi_floating)'),
    ('record_directory', '', 'yubi_floating: recorder output (empty: its default)'),
    ('task', 'put the cube on the plate', 'yubi_floating: task label of the recorded episodes'),
]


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
    sides = {'none': ['left', 'right'], 'both': ['left', 'right'], 'left': ['left'], 'right': ['right']}[
        a['hand_retarget']]
    simulator, hand, variant = a['simulator'], a['hand_retarget_hand'], a['yubi_model']
    if simulator not in SIMULATORS:
        raise RuntimeError(f'simulator {simulator!r}: ' + ' | '.join(SIMULATORS))
    sim = simulator != 'mock'
    tag = variant if hand == 'yubi' else 'en02_op'
    pose = sl.pose(context)
    stereo = a['stereo'] == 'true' and simulator == 'gz'
    yaml_path, controllers = controllers_yaml(sides, True, sim, float(a['float_gain']), hand)
    desc_share = get_package_share_directory('yubi_floating_description')
    xacro_file = os.path.join(desc_share, 'urdf', 'yubi_floating.urdf.xacro')
    xargs = (
        f' left:={str("left" in sides).lower()} right:={str("right" in sides).lower()} hand:={hand}'
        f' variant:={variant} simulator:={simulator} namespace:={NS} controllers_yaml:={yaml_path}'
        f' head_stereo:={str(stereo).lower()} stereo_baseline:={a["stereo_baseline"]}'
        f' mujoco_entity:={NS if simulator == "mujoco" else ""}'
        f' world_xyz:="{pose[0]} {pose[1]} {pose[2]}" world_yaw:={pose[3]}'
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
        ),
    ]
    if simulator in ('gz', 'mujoco', 'isaac'):
        # Deletes the rig from the simulator when teleop stops (mujoco: also spawns it)
        spawn = []
        if simulator == 'mujoco':
            root = sl.asset_root(context, 'mjcf')
            robot_xml = os.path.join(root, 'mjcf', 'robots', f'{NS}_{tag}', f'{NS}_{tag}.xml')
            sl.require_files(robot_xml, what='MuJoCo robot')
            spawn = ['--uri', robot_xml, '--pose', *pose, '--namespace', f'/{NS}',
                     '--param', f'mujoco_plugins.cameras.{NS}/head_camera.frame_name:={HEAD_FRAME}']
        actions.append(Node(
            package='sobits_sim_worlds',
            executable='sim_entity.py',
            name=f'sim_entity_{NS}',
            output='screen',
            arguments=['--sim', simulator, '--name', NS, '--timeout', a['wait_timeout']] + spawn,
        ))
    if simulator == 'gz':
        actions += [
            Node(
                package='ros_gz_sim',
                executable='create',
                output='log',
                # at the origin: the URDF's world joint holds the pose (world_xyz, world_yaw)
                arguments=['-topic', f'/{NS}/robot_description', '-name', NS],
            ),
            # Wide-angle wrist cameras: image only (camera_info_from_file adds the calibration)
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                namespace=NS,
                output='log',
                arguments=[f'/{NS}/{h}/color@sensor_msgs/msg/Image[gz.msgs.Image' for h in heads]
                + [f'/{NS}/head_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']
                + [f'/{NS}/{c}/color@sensor_msgs/msg/Image[gz.msgs.Image' for c in cams],
                remappings=[(f'/{NS}/{h}/color', f'/{NS}/{h}/color/image_raw') for h in heads]
                + [(f'/{NS}/head_camera/camera_info', f'/{NS}/head_camera/color/camera_info')]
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
                parameters=[{'use_sim_time': True, 'camera_info_url': ELP_INFO, 'frame_id': f'{c}_optical_frame'}],
            )
            for c in cams
        ]
    elif simulator in ('mujoco', 'mock'):
        # mujoco: MujocoRemoteSystem attaches to the spawned entity (it waits for it at configure)
        actions.append(Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=NS,
            output='log',
            parameters=[yaml_path, {'use_sim_time': sim}],
            remappings=[('controller_manager/robot_description', 'robot_description')],
        ))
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
                parameters=[{
                    'use_sim_time': True,
                    'in_transport': 'raw',
                    'out_transport': 'compressed',
                    f'qos_overrides./{NS}/{c}/color/image_raw.subscription.reliability': 'best_effort',
                }],
            )
            for c in heads + cams
        ]
    # Isaac hosts the controller_manager with the controllers of the exported USD (its _ros2_control.yaml)
    timeout = ['--controller-manager-timeout', '120'] + (['--switch-timeout', '30'] if simulator == 'isaac' else [])
    actions.append(Node(
        package='controller_manager',
        executable='spawner',
        namespace=NS,
        output='screen',
        arguments=controllers + ['-c', f'/{NS}/controller_manager'] + timeout,
        # Isaac's host-side controller_manager can't open the container's launch params file the spawner forwards
        parameters=[] if simulator == 'isaac' else [{'use_sim_time': sim}],
    ))
    roll = math.radians(float(a['hand_roll']))
    actions += [
        Node(
            package='sobits_teleop',
            executable='hand_retarget.py',
            name=f'hand_retarget_{s}',
            namespace=NS,
            output='screen',
            parameters=[{
                'hand': hand,
                'side': s,
                'yubi_variant': variant,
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
    if simulator == 'isaac':
        # Into the stage the runner already has (sim_world.launch.py simulator:=isaac): stop, spawn, play
        root = sl.asset_root(context, 'usd')
        usd = os.path.join(root, 'usd', 'robots', f'{NS}_{tag}', f'{NS}_{tag}.usd')
        sl.require_files(usd, what='Isaac robot')
        bringup = sl.isaac_sim_control('bringup', NS, usd, '--pose', *pose, '--wait-timeout', a['wait_timeout'])
        return [bringup, sl._then(bringup, actions, 'bringup')]
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in ARGS]
        + [OpaqueFunction(function=launch_setup)]
    )
