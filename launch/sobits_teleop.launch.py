import importlib.util
import os
import sys
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution, EqualsSubstitution, LaunchConfiguration, NotSubstitution,
)
from launch_ros.actions import Node

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'include'))
import robot_descriptor_params as rdp  # noqa: E402

FLOATING = 'yubi_floating'  # robot_name of the floating rig (include/floating_rig.launch.py)
FLOATING_LAUNCH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'include', 'floating_rig.launch.py')
_spec = importlib.util.spec_from_file_location('floating_rig', FLOATING_LAUNCH)
floating_rig = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(floating_rig)


def _floating(context):
    return LaunchConfiguration('robot_name').perform(context) == FLOATING


def _floating_setup(context, *args, **kwargs):
    """yubi_floating: Quest input on the sim clock; the rig, its retargeting and head follow come from the include."""
    if not _floating(context):
        return []
    sim = LaunchConfiguration('simulator').perform(context) != 'mock'
    return [
        SetLaunchConfiguration('device', 'quest'),
        SetLaunchConfiguration('use_sim_time', str(sim).lower()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(FLOATING_LAUNCH)),
    ]


def _retarget_sides(context):
    v = LaunchConfiguration('hand_retarget').perform(context)
    return {'none': [], 'left': ['left'], 'right': ['right'], 'both': ['left', 'right']}[v]


def _drop_joy_hand(device_yaml, sides):
    """Copy of the device YAML without the Joy hand mappings (blends, cycles, joints) of `sides`.

    hand_retarget owns those hands; the pose presets (e.g. initial_pose) are kept."""
    with open(device_yaml) as f:
        doc = yaml.safe_load(f)
    params = doc['/**']['ros__parameters']

    def prune(block, list_key, names):
        if not block or list_key not in block:
            return
        for n in names:
            block.pop(n, None)
        block[list_key] = [n for n in block[list_key] if n not in names]
        if not block[list_key]:
            del block[list_key]

    poses = params.get('controller_poses', {})
    for side in sides:
        prune(poses.get('blends'), 'blends_name', [f'hand_{side}_grip'])
        prune(poses.get('cycles'), 'cycles_name', [f'hand_{side}_toggle'])
        prune(poses.get('poses'), 'poses_name', [f'hand_{side}_open', f'hand_{side}_close'])
        prune(params.get('controller_joints'), 'groups_name', [f'hand_{side}'])
    def drop_empty(d):  # rcl's params parser rejects empty maps ({})
        for k in list(d):
            if isinstance(d[k], dict):
                drop_empty(d[k])
                if not d[k]:
                    del d[k]
    drop_empty(params)
    out = tempfile.NamedTemporaryFile('w', prefix='sobits_teleop_', suffix='.yaml', delete=False)
    yaml.safe_dump(doc, out)
    out.close()
    return out.name


def _make_hand_retarget(context, *args, **kwargs):
    if _floating(context):
        return []  # floating_rig runs its own (floating mounts)
    robot_name = LaunchConfiguration('robot_name').perform(context)
    hand = LaunchConfiguration('hand_retarget_hand').perform(context)
    mode = LaunchConfiguration('hand_retarget_mode').perform(context)
    return [Node(
        package='sobits_teleop',
        executable='hand_retarget.py',
        name=f'hand_retarget_{side}',
        output='screen',
        namespace=robot_name,
        parameters=[{
            'hand': hand,
            'side': side,
            'mode': mode,
            'backend': LaunchConfiguration('hand_retarget_backend').perform(context),
            'yubi_variant': LaunchConfiguration('yubi_model').perform(context),
            'floating': False,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    ) for side in _retarget_sides(context)]


def _make_teleop_node(context, *args, **kwargs):
    if _floating(context):
        return []  # no robot: hand_retarget and head_follow drive the rig
    pkg_name = 'sobits_teleop'
    robot_name = LaunchConfiguration('robot_name').perform(context)
    device = LaunchConfiguration('device').perform(context)
    cfg_dir = os.path.join(get_package_share_directory(pkg_name), 'config', robot_name)
    common_yaml = os.path.join(cfg_dir, 'common.yaml')
    device_yaml = os.path.join(cfg_dir, f'{device}.yaml')

    sides = _retarget_sides(context)
    if sides:
        device_yaml = _drop_joy_hand(device_yaml, sides)
    parameters = [common_yaml, device_yaml]
    desc = rdp.try_load(robot_name)
    if desc is not None:
        rdp.validate_device(desc, rdp.read_params(device_yaml))
        overrides = rdp.descriptor_params(desc)
        for key in rdp.shadowed_keys(rdp.read_params(common_yaml), overrides):
            print(f'[sobits_teleop] WARNING: {key} in common.yaml is overridden by '
                  f"robot descriptor '{desc.robot_id}'")
        parameters.append(overrides)
    if LaunchConfiguration('arm_from_hand').perform(context) == 'true':
        for side in sides:   # arm follows the tracked wrist instead of the controller grip
            parameters.append({f'controller_cartesian.arm_{side}.controller_frame_name': f'{side}_hand_odom'})
    parameters.append({'use_sim_time': LaunchConfiguration('use_sim_time')})

    return [Node(
        package=pkg_name,
        executable='sobits_teleop',
        name='sobits_teleop',
        output='screen',
        namespace=robot_name,
        parameters=parameters,
    )]


def generate_launch_description():
    pkg_name = 'sobits_teleop'

    # Launch arguments
    declare_robot_name_cmd = DeclareLaunchArgument(
        'robot_name',
        default_value='sobit_home',
        description='Robot name used to select configuration file; yubi_floating: floating grippers spawned into '
                    'a running simulator for data collection (include/floating_rig.launch.py)'
    )
    declare_device_cmd = DeclareLaunchArgument(
        'device',
        default_value='ps4',
        description='Input device type: ps4, quest, keyboard'
    )
    declare_joystick_device_cmd = DeclareLaunchArgument(
        'joystick_device',
        default_value='/dev/input/js0',
        description='Joystick device path for joy_linux node'
    )
    declare_ros_ip_cmd = DeclareLaunchArgument(
        'ros_ip',
        default_value='127.0.0.1',
        description='ROS IP address for ros_tcp_endpoint (Meta Quest controllers)'
    )
    declare_use_ds4drv_cmd = DeclareLaunchArgument(
        'use_ds4drv',
        default_value='false',
        description='Whether to launch ds4drv for PS4 controller support'
    )
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock — set true when running with sim_minimal (any simulator)'
    )
    declare_use_moveit_cmd = DeclareLaunchArgument(
        'use_moveit',
        default_value='false',
        description='Launch MoveIt arm controller for Quest arm teleoperation'
    )
    declare_use_servo_cmd = DeclareLaunchArgument(
        'use_servo',
        default_value='false',
        description='Use MoveIt Servo pose tracking instead of the plan-and-replace '
                    'moveit_arm_controller backend (device=quest && use_moveit must also be true)'
    )

    declare_hand_retarget_cmd = DeclareLaunchArgument(
        'hand_retarget',
        default_value='none',
        choices=['none', 'left', 'right', 'both'],
        description='Quest hand tracking drives these hands (hand_retarget.py on <robot_name>/quest/hand/<side>/joints); '
                    'their Joy hand mappings (grip blend, toggle, l_mcp axis) are removed'
    )
    declare_hand_retarget_hand_cmd = DeclareLaunchArgument(
        'hand_retarget_hand', default_value='en02_op', choices=['en02_op', 'yubi'],
        description='Hand mounted on the retargeted arms (config/hands/<hand>.yaml)')
    declare_hand_retarget_mode_cmd = DeclareLaunchArgument(
        'hand_retarget_mode', default_value='',
        description='EN02-OP start mode: 3finger | 2finger (empty = config default)')
    declare_hand_retarget_backend_cmd = DeclareLaunchArgument(
        'hand_retarget_backend', default_value='rules', choices=['rules', 'dex'],
        description='hand_retarget backend: rules (angle / pinch maps) | dex (dex-retargeting DexPilot; EN02-OP only)')
    declare_arm_from_hand_cmd = DeclareLaunchArgument(
        'arm_from_hand', default_value='false', choices=['true', 'false'],
        description='Arms of the hand_retarget sides track <side>_hand_odom (Quest wrist TF) instead of the controller; '
                    'still gated by the arm enable axis')
    declare_yubi_model_cmd = DeclareLaunchArgument(
        'yubi_model', default_value='lab', choices=['lab', 'official'],
        description='YUBI variant when hand_retarget_hand:=yubi (open angle)')

    # LaunchConfiguration handles runtime values
    robot_name = LaunchConfiguration('robot_name')
    device = LaunchConfiguration('device')
    joystick_device = LaunchConfiguration('joystick_device')
    ros_ip = LaunchConfiguration('ros_ip')
    use_ds4drv = LaunchConfiguration('use_ds4drv')

    # Shared input-driver include so sobits_vla_deploy can reuse the same controllers.
    controller_input_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(pkg_name),
            'launch', 'include', 'controller_input.launch.py')),
        launch_arguments={
            'robot_name': robot_name,
            'device': device,
            'joystick_device': joystick_device,
            'ros_ip': ros_ip,
            'use_ds4drv': use_ds4drv,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    # Arm-tracking backends (device=quest && use_moveit; use_servo picks exactly one).
    launch_include_dir = os.path.join(
        get_package_share_directory(pkg_name), 'launch', 'include')
    backend_args = {
        'robot_name': robot_name,
        'use_sim_time': LaunchConfiguration('use_sim_time'),
    }.items()

    arm_backend_plan_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_include_dir, 'arm_backend_plan.launch.py')),
        launch_arguments=backend_args,
        condition=IfCondition(AndSubstitution(AndSubstitution(
            EqualsSubstitution(LaunchConfiguration('device'), 'quest'),
            LaunchConfiguration('use_moveit')
        ), NotSubstitution(LaunchConfiguration('use_servo'))))
    )

    arm_backend_servo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_include_dir, 'arm_backend_servo.launch.py')),
        launch_arguments=backend_args,
        condition=IfCondition(AndSubstitution(AndSubstitution(
            EqualsSubstitution(LaunchConfiguration('device'), 'quest'),
            LaunchConfiguration('use_moveit')
        ), LaunchConfiguration('use_servo')))
    )

    return LaunchDescription([
        declare_robot_name_cmd,
        declare_device_cmd,
        declare_joystick_device_cmd,
        declare_ros_ip_cmd,
        declare_use_ds4drv_cmd,
        declare_use_sim_time_cmd,
        declare_use_moveit_cmd,
        declare_use_servo_cmd,
        declare_hand_retarget_cmd,
        declare_hand_retarget_hand_cmd,
        declare_hand_retarget_mode_cmd,
        declare_yubi_model_cmd,
        declare_arm_from_hand_cmd,
        declare_hand_retarget_backend_cmd,
        *[DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in floating_rig.ARGS],
        # Before controller_input: floating mode sets device and use_sim_time
        OpaqueFunction(function=_floating_setup),
        OpaqueFunction(function=_make_teleop_node),
        OpaqueFunction(function=_make_hand_retarget),
        arm_backend_plan_launch,
        arm_backend_servo_launch,
        controller_input_launch
    ])
