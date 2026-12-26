"""
Servo launcher.

Starts the full MoveIt Servo stack for both arms plus the
servo_target_bridge, under the /<robot_name> namespace.

servo_node needs robot_description / robot_description_semantic /
robot_description_planning.* as its OWN node parameters at startup (Jazzy
servo 2.12.4 has no URDF/SRDF-path parameters — see SERVO_MIGRATION_PLAN.md).
In this system those parameters live only on <robot_name>/move_group, so this
launch file fetches them at launch time (mirrors the C++ fetch-from-move_group
pattern in moveit_arm_controller.cpp ~lines 185-230) via an OpaqueFunction that
spins a throwaway rclpy node against move_group's parameter services.
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robot_descriptor_params as rdp  # noqa: E402


MOVE_GROUP_WAIT_TIMEOUT_S = 60.0

# rcl_interfaces/msg/ParameterType enum values.
PARAM_TYPE_NOT_SET = 0
PARAM_TYPE_BOOL = 1
PARAM_TYPE_INTEGER = 2
PARAM_TYPE_DOUBLE = 3
PARAM_TYPE_STRING = 4
PARAM_TYPE_BYTE_ARRAY = 5
PARAM_TYPE_BOOL_ARRAY = 6
PARAM_TYPE_INTEGER_ARRAY = 7
PARAM_TYPE_DOUBLE_ARRAY = 8
PARAM_TYPE_STRING_ARRAY = 9


def _parameter_value_to_python(value):
    """
    Convert an rcl_interfaces/ParameterValue to a plain Python value.

    Matches the field selected by its .type (same mapping rclpy.Parameter uses).
    """
    t = value.type
    if t == PARAM_TYPE_BOOL:
        return value.bool_value
    if t == PARAM_TYPE_INTEGER:
        return value.integer_value
    if t == PARAM_TYPE_DOUBLE:
        return value.double_value
    if t == PARAM_TYPE_STRING:
        return value.string_value
    # Empty arrays become None (caller skips them): launch_ros cannot infer an
    # element type for an empty list and raises when one reaches Node(parameters=).
    if t == PARAM_TYPE_BYTE_ARRAY:
        return list(value.byte_array_value) or None
    if t == PARAM_TYPE_BOOL_ARRAY:
        return list(value.bool_array_value) or None
    if t == PARAM_TYPE_INTEGER_ARRAY:
        return list(value.integer_array_value) or None
    if t == PARAM_TYPE_DOUBLE_ARRAY:
        return list(value.double_array_value) or None
    if t == PARAM_TYPE_STRING_ARRAY:
        return list(value.string_array_value) or None
    return None


def _fetch_move_group_params(context, *args, **kwargs):
    """
    Run at launch time, after 'robot_name' / 'use_sim_time' substitutions are resolvable.

    Fetches robot_description, robot_description_semantic, and the
    full robot_description_planning.* subtree from
    /<robot_name>/move_group, then returns the Servo + bridge launch actions
    parameterised with those values.
    """
    import rclpy
    import rclpy.executors
    from rclpy.node import Node as RclpyNode
    from rcl_interfaces.srv import ListParameters, GetParameters
    from rcl_interfaces.msg import ParameterValue

    robot_name = LaunchConfiguration('robot_name').perform(context)
    device = LaunchConfiguration('device').perform(context)
    device_config = LaunchConfiguration('device_config').perform(context)
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context)
    use_sim_time = use_sim_time_str.lower() in ('true', '1', 'yes')
    # Optional yaml listed after arm_backend_servo.yaml for the servo nodes (per-caller tuning).
    servo_params_file = LaunchConfiguration('servo_params_file').perform(context).strip()

    pkg_share = get_package_share_directory('sobits_teleop')
    robot_params = rdp.read_params(f'{pkg_share}/config/{robot_name}/common.yaml')

    # Robots whose MoveIt runs outside <robot_name> (e.g. omx_f: /move_group) name
    # it in common.yaml; default keeps the /<robot_name>/move_group convention.
    move_group_node_name = (robot_params.get('robot_topic_name', {}).get('move_group_node')
                            or f'/{robot_name}/move_group')

    # Dedicated rclpy context — launch_ros already owns the default one in-process.
    ctx = rclpy.Context()
    # args=[]: None would parse sys.argv and warn about the launch's `key:=value` args.
    rclpy.init(context=ctx, args=[])
    fetch_node = None
    try:
        fetch_node = RclpyNode('servo_arms_launch_param_fetch', context=ctx)
        executor = rclpy.executors.SingleThreadedExecutor(context=ctx)
        executor.add_node(fetch_node)
        fetch_node.get_logger().info(
            f"Fetching robot_description(_semantic|_planning.*) from '{move_group_node_name}' ...")

        list_params_client = fetch_node.create_client(
            ListParameters, f'{move_group_node_name}/list_parameters')
        get_params_client = fetch_node.create_client(
            GetParameters, f'{move_group_node_name}/get_parameters')

        if not list_params_client.wait_for_service(timeout_sec=MOVE_GROUP_WAIT_TIMEOUT_S) or \
           not get_params_client.wait_for_service(timeout_sec=MOVE_GROUP_WAIT_TIMEOUT_S):
            raise RuntimeError(
                f"arm_backend_servo.launch.py: '{move_group_node_name}' parameter services "
                f'were not available within {MOVE_GROUP_WAIT_TIMEOUT_S:.0f} s — is '
                f"move_group running under namespace '/{robot_name}'? Aborting launch.")

        def call_sync(client, request, what):
            future = client.call_async(request)
            executor.spin_until_future_complete(future, timeout_sec=MOVE_GROUP_WAIT_TIMEOUT_S)
            if not future.done() or future.result() is None:
                raise RuntimeError(
                    f"arm_backend_servo.launch.py: {what} call to '{move_group_node_name}' "
                    f'timed out or failed. Aborting launch.')
            return future.result()

        # move_group returns an EMPTY list for a whole GetParameters batch if any
        # name is unset (verified), so fetch one name at a time and skip empties.
        def get_params_chunked(names, what):
            values = []
            for name in names:
                req = GetParameters.Request()
                req.names = [name]
                resp = call_sync(get_params_client, req, f'{what} <{name}>')
                if resp.values:
                    values.append(resp.values[0])
                else:
                    # Unset/undeliverable single param: emit a NOT_SET placeholder
                    # so downstream zip(names, values) stays index-aligned.
                    placeholder = ParameterValue()
                    placeholder.type = PARAM_TYPE_NOT_SET
                    values.append(placeholder)
            return values

        # ── robot_description / robot_description_semantic ────────────────
        # One name per call: an unset robot_description would empty the whole batch.
        base_values = get_params_chunked(
            ['robot_description', 'robot_description_semantic'],
            'get_parameters(robot_description*)')
        robot_description_value = base_values[0].string_value
        robot_description_semantic_value = base_values[1].string_value

        # move_group launched without a URDF (e.g. omx_f_moveit.launch.py) reads
        # the model from the /robot_description topic and leaves the parameter
        # unset; fall back to robot_state_publisher's copy.
        rd_node = robot_params.get('robot_topic_name', {}).get('robot_description_node')
        if not robot_description_value and rd_node:
            fetch_node.get_logger().info(
                f"robot_description unset on '{move_group_node_name}' — "
                f"fetching it from '{rd_node}'")
            rd_client = fetch_node.create_client(GetParameters, f'{rd_node}/get_parameters')
            if not rd_client.wait_for_service(timeout_sec=MOVE_GROUP_WAIT_TIMEOUT_S):
                raise RuntimeError(
                    f"arm_backend_servo.launch.py: '{rd_node}' parameter service "
                    f'not available within {MOVE_GROUP_WAIT_TIMEOUT_S:.0f} s. Aborting launch.')
            rd_req = GetParameters.Request()
            rd_req.names = ['robot_description']
            rd_resp = call_sync(rd_client, rd_req, 'get_parameters(robot_description)')
            if rd_resp.values:
                robot_description_value = rd_resp.values[0].string_value

        if not robot_description_value:
            raise RuntimeError(
                f"arm_backend_servo.launch.py: robot_description is empty on "
                f"'{move_group_node_name}'"
                + (f" and '{rd_node}'" if rd_node else '')
                + ' — aborting launch.')
        if not robot_description_semantic_value:
            raise RuntimeError(
                f"arm_backend_servo.launch.py: robot_description_semantic is empty on "
                f"'{move_group_node_name}' — aborting launch.")

        fetch_node.get_logger().info(
            f'robot_description fetched ({len(robot_description_value)} chars)')

        # ── robot_description_planning.* (recursive list, then get) ────────
        list_req = ListParameters.Request()
        list_req.prefixes = ['robot_description_planning']
        list_req.depth = 0  # recursive
        list_resp = call_sync(
            list_params_client, list_req, 'list_parameters(robot_description_planning)')

        planning_params = {}
        names = list(list_resp.result.names)
        if names:
            planning_values = get_params_chunked(
                names, 'get_parameters(robot_description_planning.*)')
            for name, value in zip(names, planning_values):
                if value.type == PARAM_TYPE_NOT_SET:
                    continue
                py_value = _parameter_value_to_python(value)
                if py_value is None:  # unset or empty array — cannot be passed on
                    continue
                planning_params[name] = py_value
            fetch_node.get_logger().info(
                f'robot_description_planning: fetched {len(planning_params)} / '
                f'{len(names)} sub-parameters')
        else:
            fetch_node.get_logger().warn(
                'robot_description_planning namespace empty on move_group — '
                'Servo joint-limit awareness may be degraded')

        # ── robot_description_kinematics.* ── without the IK params servo emits
        # zero commands; fetch from move_group the same way as _planning.*.
        kin_list_req = ListParameters.Request()
        kin_list_req.prefixes = ['robot_description_kinematics']
        kin_list_req.depth = 0  # recursive
        kin_list_resp = call_sync(
            list_params_client, kin_list_req, 'list_parameters(robot_description_kinematics)')

        kinematics_params = {}
        kin_names = list(kin_list_resp.result.names)
        if kin_names:
            kin_values = get_params_chunked(
                kin_names, 'get_parameters(robot_description_kinematics.*)')
            for name, value in zip(kin_names, kin_values):
                if value.type == PARAM_TYPE_NOT_SET:
                    continue
                py_value = _parameter_value_to_python(value)
                if py_value is None:  # unset or empty array — cannot be passed on
                    continue
                kinematics_params[name] = py_value
            fetch_node.get_logger().info(
                f'robot_description_kinematics: fetched {len(kinematics_params)} / '
                f'{len(kin_names)} sub-parameters')
        else:
            fetch_node.get_logger().warn(
                'robot_description_kinematics namespace empty on move_group — '
                'Servo POSE tracking will have no IK solver and emit no commands')
    finally:
        if fetch_node is not None:
            fetch_node.destroy_node()
        rclpy.shutdown(context=ctx)

    # ── Build the Servo + bridge nodes with the fetched parameters ────────

    common_model_params = {
        'robot_description': robot_description_value,
        'robot_description_semantic': robot_description_semantic_value,
        **planning_params,
        **kinematics_params,
    }

    # Per-arm identity comes from the device yaml and the robot descriptor; this yaml carries only
    # tuning shared by all nodes.
    servo_yaml = f'{pkg_share}/config/{robot_name}/arm_backend_servo.yaml'

    # The same device yaml as the sobits_teleop node (sobits_teleop.launch.py passes device_config).
    if not device_config:
        device_config = f'{device}_servo' if device in ('ps4', 'keyboard') else device
    device_yaml = f'{pkg_share}/config/{robot_name}/{device_config}.yaml'
    if not os.path.exists(device_yaml):
        raise RuntimeError(f'arm_backend_servo.launch.py: {device_yaml} not found.')
    device_params = rdp.read_params(device_yaml)
    desc = rdp.try_load(robot_name)
    traj_topics, base_frame = rdp.backend_topics(desc, robot_params)

    controller_cartesian = device_params.get('controller_cartesian') or {}
    arm_entries = []  # (planning_group, controller_cartesian block)
    # Same rule as the sobits_teleop node: an arm names an end effector and is
    # driven by a Quest controller (controller_frame_name) or by sticks (axes).
    # The group name IS the planning group, so no separate list is needed.
    for group in controller_cartesian.get('groups_name', []):
        block = controller_cartesian.get(group, {})
        if (isinstance(block, dict) and 'end_effector_frame_name' in block
                and ('controller_frame_name' in block or 'axes' in block)):
            arm_entries.append((group, block))
    if not arm_entries:
        raise RuntimeError(
            f'arm_backend_servo.launch.py: no controller_cartesian group in {device_yaml} '
            'defines end_effector_frame_name plus controller_frame_name (Quest) or '
            'axes (PS4/keyboard) — nothing to servo.')
    print(f'[arm_backend_servo] arms {[a for a, _ in arm_entries]} from {device_yaml}')

    servo_nodes = []
    bridge_arm_params = {'servo_bridge.arms': [a for a, _ in arm_entries]}
    for arm, block in arm_entries:
        if desc is not None:
            rdp.check_ee_frames(desc, arm, block['end_effector_frame_name'],
                                block.get('target_frame_name'))
        servo_nodes.append(Node(
            package='moveit_servo',
            executable='servo_node',
            name=f'servo_{arm}',
            namespace=robot_name,
            output='screen',
            # Later entries win: the yaml may override move_group's
            # robot_description_kinematics (servo-only IK solver).
            parameters=[
                common_model_params,
                servo_yaml,
                *([servo_params_file] if servo_params_file else []),
                {
                    'moveit_servo.move_group_name': arm,
                    'moveit_servo.command_out_topic': traj_topics[arm],
                    'use_sim_time': use_sim_time,
                },
            ],
        ))
        if desc is not None:
            bridge_arm_params[f'servo_bridge.{arm}.base_frame_name'] = base_frame
        # The device yaml is also the authority for what the target TF means.
        if 'target_frame_name' in block:
            bridge_arm_params[f'servo_bridge.{arm}.target_frame_name'] = \
                block['target_frame_name']
        if 'end_effector_frame_name' in block:
            bridge_arm_params[f'servo_bridge.{arm}.end_effector_frame_name'] = \
                block['end_effector_frame_name']

    servo_target_bridge_node = Node(
        package='sobits_teleop',
        executable='servo_target_bridge',
        name='servo_target_bridge',
        namespace=robot_name,
        output='screen',
        parameters=[
            servo_yaml,
            bridge_arm_params,
            {'use_sim_time': use_sim_time},
        ],
    )

    return servo_nodes + [servo_target_bridge_node]


def generate_launch_description():
    declare_robot_name_cmd = DeclareLaunchArgument(
        'robot_name',
        default_value='sobit_home',
        description='Robot name used to select configuration files and namespace'
    )
    declare_device_cmd = DeclareLaunchArgument(
        'device', default_value='quest', description='Input device'
    )
    declare_device_config_cmd = DeclareLaunchArgument(
        'device_config', default_value='',
        description='Device yaml basename the sobits_teleop node loads (e.g. ps4_servo); '
                    'empty derives it from device'
    )
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock'
    )

    declare_servo_params_file_cmd = DeclareLaunchArgument(
        'servo_params_file',
        default_value='',
        description='Extra servo-node params yaml over arm_backend_servo.yaml (empty = none)'
    )

    return LaunchDescription([
        declare_robot_name_cmd,
        declare_device_cmd,
        declare_device_config_cmd,
        declare_use_sim_time_cmd,
        declare_servo_params_file_cmd,
        OpaqueFunction(function=_fetch_move_group_params),
    ])
