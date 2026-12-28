"""Every robot's ps4.yaml and keyboard.yaml follow the shared layout of the README: same button, same action."""
import os

import pytest
import yaml

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config')
CROSS, CIRCLE, TRIANGLE, SQUARE, L1, R1, L2, R2, SHARE, OPTIONS, L3, R3 = [*range(10), 11, 12]
ROBOTS = ['sobit_home', 'sobit_light', 'sobit_pro', 'sobit_edu', 'sobit_mini', 'omx_f']
# First match wins: the part of the robot a joint belongs to, by name
PARTS = [('head', TRIANGLE), ('body', R2), ('hand', L1), ('gripper', L1), ('shoulder', CIRCLE), ('wrist', SQUARE),
         ('elbow', CROSS), ('forearm', CROSS), ('upper_roll', CIRCLE), ('upper_flex', CROSS),
         ('joint1', CIRCLE), ('joint2', CIRCLE), ('joint3', CROSS), ('joint4', SQUARE), ('joint5', SQUARE)]
POSES = {'initial_pose': TRIANGLE, 'home': TRIANGLE, 'detecting_pose': CIRCLE}


def _params(robot, name):
    with open(os.path.join(CONFIG, robot, f'{name}.yaml')) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def _keys(node):
    if isinstance(node, dict):
        for k, v in node.items():
            yield k
            yield from _keys(v)


@pytest.mark.parametrize('robot', ROBOTS)
def test_joint_buttons(robot):
    joints = _params(robot, 'ps4')['controller_joints']
    for group in joints['groups_name']:
        for name in joints[group]['joints_name']:
            want = next(b for part, b in PARTS if part in name)
            assert joints[group][name]['button'] == want, name


@pytest.mark.parametrize('robot', ROBOTS)
def test_one_joint_per_stick_direction(robot):
    joints = _params(robot, 'ps4')['controller_joints']
    used = [(e['button'], e['axis']) for g in joints['groups_name'] for e in
            (joints[g][n] for n in joints[g]['joints_name'])]
    assert len(used) == len(set(used))


@pytest.mark.parametrize('robot', ROBOTS)
def test_gripper_axis(robot):
    params = _params(robot, 'ps4')
    joints, blends = params['controller_joints'], params['controller_poses'].get('blends', {})
    axes = {n: joints[g][n]['axis'] for g in joints['groups_name'] for n in joints[g]['joints_name']
            if joints[g][n]['button'] == L1 and not n.endswith('l_mcp_joint')}
    axes.update({n: blends[n]['axis'] for n in blends.get('blends_name', [])})
    assert axes
    for name, axis in axes.items():
        assert axis == (3 if 'right' in name or name.startswith('r_') else 0), name


def test_home_hands_open_outward():
    blends = _params('sobit_home', 'ps4')['controller_poses']['blends']
    assert blends['hand_left_grip']['axis_sign'] == -1
    assert blends['hand_right_grip']['axis_sign'] == 1


def test_home_finger_pose_range_matches_the_hand_modes():
    params = _params('sobit_home', 'ps4')
    joints, blends = params['controller_joints'], params['controller_poses']['blends']
    with open(os.path.join(CONFIG, 'hands', 'en02_op.yaml')) as f:
        modes = yaml.safe_load(f)['modes']
    for side, axis in (('left', 1), ('right', 4)):
        jog = joints[f'hand_{side}'][f'hand_{side}_finger_l_mcp_joint']
        two, three = (modes[m]['finger_l_mcp_joint'][side] for m in ('2finger', '3finger'))
        assert (jog['min_pos'], jog['max_pos']) == (min(two, three), max(two, three))
        assert jog['axis'] == axis and jog['axis_sign'] * (three - two) > 0  # stick up: 3-finger
        grip = blends[f'hand_{side}_grip']
        assert (jog['dominant_over'], grip['dominant_over']) == (grip['axis'], axis)


@pytest.mark.parametrize('robot', ROBOTS)
def test_poses_and_gripper(robot):
    poses = _params(robot, 'ps4')['controller_poses']
    assert poses['trigger'] == SHARE
    for name, button in POSES.items():
        if name in poses['poses']['poses_name']:
            assert poses['poses'][name]['button'] == button
    for name in poses['cycles']['cycles_name']:
        assert poses['cycles'][name]['button'] == (R3 if 'right' in name else L3)
    for name in poses.get('blends', {}).get('blends_name', []):
        assert poses['blends'][name]['enable_button'] == L1


@pytest.mark.parametrize('robot', ROBOTS + ['gz_human'])
def test_base(robot):
    params = _params(robot, 'ps4')
    assert not [k for k in _keys(params) if k.startswith('fast_')]
    base = params.get('controller_velocity')
    if base:
        assert (base['enable_button'], base['linear']['x_axis'], base['angular']['axis']) == (R1, 1, 3)


@pytest.mark.parametrize('robot', ['sobit_home', 'sobit_light', 'sobit_pro', 'omx_f'])
def test_servo(robot):
    params = _params(robot, 'ps4_servo')
    assert set(params['controllers_name']) == {'controller_cartesian', *_params(robot, 'ps4')['controllers_name']}
    arms = params['controller_cartesian']
    if len(arms['groups_name']) > 1:
        assert arms['select_button'] == OPTIONS
    for arm in arms['groups_name']:
        assert arms[arm]['enable_button'] == L2
        assert arms[arm].get('rotate_button', R2) == R2


@pytest.mark.parametrize('robot', ROBOTS + ['gz_human'])
def test_keyboard_matches_ps4(robot):
    for suffix in ('', '_servo'):
        ps4, keyboard = (os.path.exists(os.path.join(CONFIG, robot, f'{d}{suffix}.yaml')) for d in ('ps4', 'keyboard'))
        assert ps4 == keyboard
        if ps4:
            assert _params(robot, f'keyboard{suffix}') == _params(robot, f'ps4{suffix}')


def test_keyboard_sends_ps4_numbers():
    with open(os.path.join(CONFIG, 'keyboard_joy.yaml')) as f:
        keys = yaml.safe_load(f)
    assert keys['buttons'] == {'q': TRIANGLE, 'w': CIRCLE, 'e': CROSS, 'r': SQUARE, 'a': R2, 'f': R1, 'd': L2,
                               'z': SHARE, 's': L1, 'x': OPTIONS, 'c': L3, 'v': R3}
    assert not set(keys['buttons']) & set(keys['axes'])
