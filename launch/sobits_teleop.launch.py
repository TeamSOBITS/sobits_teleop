import importlib.util
import os
import sys


from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution, EqualsSubstitution, LaunchConfiguration, NotSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'include'))
import hand_config  # noqa: E402
import robot_descriptor_params as rdp  # noqa: E402

# robot_name of the floating rigs (include/floating_teleop.launch.py): <hand>_floating, the hand package's rig
FLOATING_SUFFIX = '_floating'
FLOATING_LAUNCH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'include', 'floating_teleop.launch.py')
_spec = importlib.util.spec_from_file_location('floating_teleop', FLOATING_LAUNCH)
floating_teleop = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(floating_teleop)


def _floating(context):
    return LaunchConfiguration('robot_name').perform(context).endswith(FLOATING_SUFFIX)


def _floating_setup(context, *args, **kwargs):
    """<hand>_floating: Quest input; retargeting, head follow and the recorder come from the include (the
    rig runs from its own sim_minimal.launch.py, like any robot)."""
    if not _floating(context):
        return []
    return [
        SetLaunchConfiguration('device', 'quest'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(FLOATING_LAUNCH)),
    ]


def _retarget_sides(context):
    v = LaunchConfiguration('hand_retarget').perform(context)
    return {'none': [], 'left': ['left'], 'right': ['right'], 'both': ['left', 'right']}[v]


def _hands(context):
    """{side: hand} of hand_left_type / hand_right_type (the robot's own xacro arguments)."""
    return {s: LaunchConfiguration(f'hand_{s}_type').perform(context) for s in hand_config.SIDES}


def _make_hand_retarget(context, *args, **kwargs):
    if _floating(context):
        return []  # floating_teleop runs its own (floating mounts)
    robot_name = LaunchConfiguration('robot_name').perform(context)
    hands = _hands(context)
    mode = LaunchConfiguration('hand_retarget_mode').perform(context)
    return [Node(
        package='sobits_teleop',
        executable='hand_retarget.py',
        name=f'hand_retarget_{side}',
        output='screen',
        namespace=robot_name,
        parameters=[{
            'hand': hands[side],
            'side': side,
            'mode': mode,
            'backend': LaunchConfiguration('hand_retarget_backend').perform(context),
            'variant': LaunchConfiguration('yubi_model').perform(context),
            'floating': False,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    ) for side in _retarget_sides(context) if hands[side] != 'none']


def _pick_device_config(context, *args, **kwargs):
    """device_config: basename of the device yaml. Sticks with Servo or the whole-body controller use
    <device>_servo (loaded over <device>.yaml).

    ps5 and keyboard without their own file use the ps4 one: the DualSense has the same joy layout under the kernel's
    hid-playstation / hid-sony drivers, and config/keyboard_joy.yaml gives the keys the PS4 button numbers.
    """
    robot_name = 'floating' if _floating(context) else LaunchConfiguration('robot_name').perform(context)
    device = LaunchConfiguration('device').perform(context)
    def on(name):
        return LaunchConfiguration(name).perform(context).lower() == 'true'

    # The whole-body controller follows the same stick-driven target frame as Servo
    stick_arm = device != 'quest' and (on('use_wbc') or (on('use_moveit') and on('use_servo')))
    suffix = '_servo' if stick_arm else ''
    cfg_dir = os.path.join(get_package_share_directory('sobits_teleop'), 'config', robot_name)
    if device in ('ps5', 'keyboard') and not os.path.exists(os.path.join(cfg_dir, f'{device}.yaml')):
        print(f'[sobits_teleop] no config/{robot_name}/{device}.yaml; device {device} uses ps4{suffix}.yaml '
              '(same button and axis numbers)')
        device = 'ps4'
    print(f'[sobits_teleop] config/{robot_name}/{device}{suffix}.yaml')
    return [SetLaunchConfiguration('device_config', device + suffix)]


def _make_teleop_node(context, *args, **kwargs):
    pkg_name = 'sobits_teleop'
    robot_name = LaunchConfiguration('robot_name').perform(context)
    # floating rigs: the hand part of SOBIT HOME's mapping (controller input); hand_retarget moves the hands
    floating = _floating(context)
    cfg_dir = os.path.join(get_package_share_directory(pkg_name), 'config',
                           'floating' if floating else robot_name)
    common_yaml = os.path.join(cfg_dir, 'common.yaml')
    device_config = LaunchConfiguration('device_config').perform(context)
    device_yaml = os.path.join(cfg_dir, device_config.removesuffix('_servo') + '.yaml')

    sides = [] if floating else _retarget_sides(context)
    hands = _hands(context)
    variant = LaunchConfiguration('yubi_model').perform(context)
    desc = rdp.try_load(robot_name, args={**{f'hand_{s}_type': h for s, h in hands.items()}, 'yubi_model': variant})
    # Robots with an end effector per arm (descriptor arg hand_<side>_type) get each hand's presets
    per_arm = desc is not None and all(f'hand_{s}_type' in desc.urdf.args for s in hand_config.SIDES)
    device_yaml = hand_config.fit_device(device_yaml, get_package_share_directory(pkg_name),
                                         hands if per_arm else None, variant)
    device_yamls = [device_yaml]
    if device_config.endswith('_servo'):  # adds the stick arm to the device's own mapping
        device_yamls.append(os.path.join(cfg_dir, device_config + '.yaml'))
    parameters = [common_yaml, *device_yamls]
    if desc is not None:
        for path in device_yamls:
            rdp.validate_device(desc, rdp.read_params(path))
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


def _make_wbc(context, *args, **kwargs):
    """use_wbc: the whole-body controller follows the target frames instead of a MoveIt backend."""
    if LaunchConfiguration('use_wbc').perform(context).lower() != 'true' or _floating(context):
        return []
    robot_name = LaunchConfiguration('robot_name').perform(context)
    try:
        wbc_launch = os.path.join(get_package_share_directory('sobits_wbc'), 'launch', 'wbc.launch.py')
    except PackageNotFoundError:
        raise RuntimeError('use_wbc:=true needs the package sobits_wbc (github.com/TeamSOBITS/sobits_wbc)')
    desc = rdp.try_load(robot_name)
    # Only robots with a hand per arm have these xacro arguments
    hands = [f'hand_{s}_type:={h}' for s, h in _hands(context).items()
             if desc is not None and f'hand_{s}_type' in desc.urdf.args]
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(wbc_launch),
        launch_arguments={
            'robot': robot_name,
            'use_sim_time': LaunchConfiguration('use_sim_time').perform(context),
            'mode': LaunchConfiguration('wbc_mode').perform(context),
            'xacro_args': ' '.join(hands),
        }.items(),
    )]


def _make_record_bridge(context, *args, **kwargs):
    """Bridge the app's Record / Save / Discard to this robot's recorder (idle until one runs)."""
    if LaunchConfiguration('device').perform(context) != 'quest':
        return []
    # floating rigs label their episodes (task); robots keep their recorder's own label
    task = LaunchConfiguration('task').perform(context) if _floating(context) else ''
    return [Node(
        package='sobits_teleop',
        executable='quest_record_bridge.py',
        namespace=LaunchConfiguration('robot_name').perform(context),
        output='screen',
        parameters=[{'task': task}],
    )]


def generate_launch_description():
    pkg_name = 'sobits_teleop'

    # Launch arguments
    declare_robot_name_cmd = DeclareLaunchArgument(
        'robot_name',
        default_value='sobit_home',
        description='Robot name used to select configuration file; <hand>_floating (en02_op_floating, '
                    'yubi_floating): the hand package\'s floating rig (include/floating_teleop.launch.py)'
    )
    declare_device_cmd = DeclareLaunchArgument(
        'device',
        default_value='ps4',
        description='Input device type: ps4, ps5 (DualSense), keyboard, quest; ps5 and keyboard use ps4.yaml '
                    'unless the robot has its own file'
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
        description='Whether to launch ds4drv alongside a PS4 controller (DualShock 4 only; ignored for ps5)'
    )
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock — set true when running with sim_minimal (any simulator)'
    )
    declare_use_moveit_cmd = DeclareLaunchArgument(
        'use_moveit',
        default_value='false',
        description='Enable the arm-tracking backend (plan: Quest only; servo: Quest/PS4/keyboard)'
    )
    declare_use_servo_cmd = DeclareLaunchArgument(
        'use_servo',
        default_value='false',
        description='Use MoveIt Servo pose tracking instead of the plan-and-replace '
                    'moveit_arm_controller backend (use_moveit must also be true)'
    )
    declare_use_wbc_cmd = DeclareLaunchArgument(
        'use_wbc',
        default_value='false',
        description='Track with the whole-body controller (sobits_wbc) instead of a MoveIt backend '
                    '(any device; use_moveit and use_servo are then ignored)'
    )
    declare_wbc_mode_cmd = DeclareLaunchArgument(
        'wbc_mode', default_value='arm_only', choices=['arm_only', 'arm_lift'],
        description='use_wbc: arm_only keeps the lift where it is, arm_lift lets it help'
    )

    declare_hand_retarget_cmd = DeclareLaunchArgument(
        'hand_retarget',
        default_value='none',
        choices=['none', 'left', 'right', 'both'],
        description='Quest hand tracking drives these hands (hand_retarget.py on <robot_name>/quest/hand/<side>/joints); '
                    'their Joy hand mappings (grip blend, toggle, l_mcp axis) are removed'
    )
    declare_hand_type_cmds = [DeclareLaunchArgument(
        f'hand_{s}_type', default_value='en02_op', choices=list(hand_config.HANDS),
        description=f'End effector on the {s} arm, as the robot launch\'s hand_{s}_type (config/hands/<hand>.yaml: '
                    'controller presets, retargeting)') for s in hand_config.SIDES]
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
        description='YUBI build of a yubi hand (open angle), as the robot launch\'s yubi_model')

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

    # Arm-tracking backends, exactly one runs: use_wbc, else use_moveit with or without use_servo
    # (plan: quest only).
    launch_include_dir = os.path.join(
        get_package_share_directory(pkg_name), 'launch', 'include')
    backend_args = {
        'robot_name': robot_name,
        'device_config': LaunchConfiguration('device_config'),
        'use_sim_time': LaunchConfiguration('use_sim_time'),
    }.items()

    use_moveit_backend = AndSubstitution(
        LaunchConfiguration('use_moveit'), NotSubstitution(LaunchConfiguration('use_wbc')))

    arm_backend_plan_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_include_dir, 'arm_backend_plan.launch.py')),
        launch_arguments=backend_args,
        condition=IfCondition(AndSubstitution(AndSubstitution(
            EqualsSubstitution(device, 'quest'), use_moveit_backend),
            NotSubstitution(LaunchConfiguration('use_servo'))))
    )

    arm_backend_servo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_include_dir, 'arm_backend_servo.launch.py')),
        launch_arguments=backend_args,
        condition=IfCondition(AndSubstitution(AndSubstitution(
            PythonExpression(["'", device, "' in ('quest', 'ps4', 'ps5', 'keyboard')"]),
            use_moveit_backend), LaunchConfiguration('use_servo')))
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
        declare_use_wbc_cmd,
        declare_wbc_mode_cmd,
        declare_hand_retarget_cmd,
        *declare_hand_type_cmds,
        declare_hand_retarget_mode_cmd,
        declare_yubi_model_cmd,
        declare_arm_from_hand_cmd,
        declare_hand_retarget_backend_cmd,
        *[DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in floating_teleop.ARGS],
        # Before controller_input: floating mode sets device
        OpaqueFunction(function=_floating_setup),
        # Before the teleop node and the servo backend: both read the same device yaml
        OpaqueFunction(function=_pick_device_config),
        OpaqueFunction(function=_make_teleop_node),
        OpaqueFunction(function=_make_hand_retarget),
        OpaqueFunction(function=_make_record_bridge),
        arm_backend_plan_launch,
        arm_backend_servo_launch,
        OpaqueFunction(function=_make_wbc),
        controller_input_launch
    ])
