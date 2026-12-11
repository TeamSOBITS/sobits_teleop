#!/usr/bin/env python3
"""Spawn a robot into a running simulator and delete it again when stopped (SIGINT / SIGTERM).

  sim_entity.py --sim mujoco --name yubi_floating --uri <robot.xml> --pose X Y Z YAW
      [--namespace /yubi_floating] [--param mujoco_plugins.cameras.yubi_floating/head_camera.frame_name:=<frame>]
  sim_entity.py --sim gz|isaac --name yubi_floating            (no --uri: the entity is spawned elsewhere;
                                                                 only deleted on exit)

mujoco: mujoco_sim_server's simulation_interfaces (/mujoco_sim_server); --param values are set on the server first
(e.g. camera frames for the entity's cameras). gz: /gzserver/delete_entity. isaac: a deleted robot cannot be spawned
again in the runner (its sensor writers and controller_manager outlive the prim), so the current world is reloaded
and played instead: the stage is back to the world alone. Exit 0 after a clean delete, 1 on errors.
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import threading

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from simulation_interfaces.msg import Result
from simulation_interfaces.srv import DeleteEntity, GetCurrentWorld, SpawnEntity

MUJOCO = '/mujoco_sim_server'


def call(node, srv_type, name, request, timeout):
    client = node.create_client(srv_type, name)
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError(f'{name} not available after {timeout:.0f} s: is the simulator running?')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if future.result() is None:
        raise RuntimeError(f'{name}: no answer')
    return future.result()


def set_params(node, server, assignments, timeout):
    params = []
    for a in assignments:
        name, sep, value = a.partition(':=')
        if not sep:
            raise RuntimeError(f"--param '{a}': expected name:=value")
        params.append(Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_STRING,
                                                                string_value=value)))
    if not params:
        return
    res = call(node, SetParameters, f'{server}/set_parameters', SetParameters.Request(parameters=params), timeout)
    for p, r in zip(params, res.results):
        if not r.successful:
            raise RuntimeError(f'{p.name}: {r.reason}')


def spawn_mujoco(node, a):
    set_params(node, MUJOCO, a.param, a.timeout)
    req = SpawnEntity.Request(name=a.name, uri=os.path.abspath(a.uri), entity_namespace=a.namespace)
    x, y, z, yaw = a.pose
    req.initial_pose.header.frame_id = 'world'
    req.initial_pose.pose.position.x, req.initial_pose.pose.position.y, req.initial_pose.pose.position.z = x, y, z
    req.initial_pose.pose.orientation.z, req.initial_pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    res = call(node, SpawnEntity, f'{MUJOCO}/spawn_entity', req, a.timeout)
    if res.result.result != Result.RESULT_OK:
        raise RuntimeError(f'spawn {a.name}: {res.result.error_message} (code {res.result.result})')
    node.get_logger().info(f'Spawned {a.name} at ({x:.3f}, {y:.3f}, {z:.3f}, yaw {yaw:.3f})')


def delete(node, a):
    if a.sim == 'isaac':
        res = call(node, GetCurrentWorld, '/get_current_world', GetCurrentWorld.Request(), a.timeout)
        uri = res.world.world_resource.uri
        if not uri:
            raise RuntimeError('isaac: no world loaded to reload')
        script = os.path.join(get_package_prefix('sobits_sim_worlds'), 'lib', 'sobits_sim_worlds',
                              'isaac_sim_control.py')
        for step in (['load-world', uri], ['state', 'play']):
            rc = subprocess.call([script, *step, '--timeout', str(a.timeout)])
            if rc != 0:
                raise RuntimeError(f'isaac {step[0]}: exit {rc}')
        node.get_logger().info(f'Isaac world reloaded without {a.name}: {uri}')
        return
    server = MUJOCO if a.sim == 'mujoco' else '/gzserver'
    res = call(node, DeleteEntity, f'{server}/delete_entity', DeleteEntity.Request(entity=a.name), a.timeout)
    if res.result.result not in (Result.RESULT_OK, Result.RESULT_NOT_FOUND):
        raise RuntimeError(f'delete {a.name}: {res.result.error_message} (code {res.result.result})')
    node.get_logger().info(f'Deleted {a.name}')


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--sim', required=True, choices=['gz', 'mujoco', 'isaac'])
    p.add_argument('--name', required=True)
    p.add_argument('--uri', default='', help='mujoco: robot MJCF to spawn (empty: delete on exit only)')
    p.add_argument('--pose', nargs=4, type=float, default=[0.0] * 4, metavar=('X', 'Y', 'Z', 'YAW'))
    p.add_argument('--namespace', default='', help='entity namespace (mujoco: camera topics; default /<name>)')
    p.add_argument('--param', action='append', default=[], help='mujoco: server parameter name:=value (string)')
    p.add_argument('--timeout', type=float, default=60.0)
    p.add_argument('--no-delete', action='store_true', help='leave the entity in the sim on exit')
    a = p.parse_args(remove_ros_args(sys.argv)[1:])

    # Own signal handling: the delete on exit still needs the ROS context
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(f'sim_entity_{a.name}')
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    rc = 0
    try:
        if a.uri:
            if a.sim != 'mujoco':
                raise RuntimeError('--uri is for mujoco; gz and isaac spawn through their own tools')
            spawn_mujoco(node, a)
        stop.wait()
        if not a.no_delete:
            delete(node, a)
    except RuntimeError as e:
        node.get_logger().error(str(e))
        rc = 1
    node.destroy_node()
    rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
