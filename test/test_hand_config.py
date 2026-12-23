import os
import sys

import pytest
import yaml

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'launch', 'include'))
import hand_config  # noqa: E402,I100
import robot_descriptor_params as rdp  # noqa: E402,I100

SHARE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
QUEST = os.path.join(SHARE, 'config', 'sobit_home', 'quest.yaml')


def _fit(hands):
    path = hand_config.fit_device(QUEST, SHARE, hands, 'lab')
    with open(path) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def _pose(p, name, group):
    return p['controller_poses']['poses'][name].get(group)


def test_en02_op_presets_fill_every_hand_pose():
    p = _fit({'left': 'en02_op', 'right': 'en02_op'})
    init = _pose(p, 'initial_pose', 'hand_left')
    assert init['joints_name'][2] == 'hand_left_finger_l_mcp_joint' and init['positions'][2] == -1.5707
    assert _pose(p, 'hand_right_close', 'hand_right')['positions'][-1] == -1.571
    assert p['controller_joints']['hand_left']['joints_name'] == ['hand_left_finger_l_mcp_joint']


def test_yubi_left_keeps_the_bindings_and_drops_the_spread_jog():
    p = _fit({'left': 'yubi', 'right': 'en02_op'})
    assert _pose(p, 'hand_left_open', 'hand_left') == {'joints_name': ['left_right_finger_joint'],
                                                        'positions': [0.94]}
    assert _pose(p, 'hand_left_close', 'hand_left')['positions'] == [-0.115]   # pad tips meet
    assert 'hand_left_grip' in p['controller_poses']['blends']['blends_name']
    assert 'hand_left' not in p['controller_joints'].get('groups_name', [])
    assert 'hand_right' in p['controller_joints']['groups_name']


def test_yubi_official_build_opens_less():
    path = hand_config.fit_device(QUEST, SHARE, {'left': 'yubi', 'right': 'yubi'}, 'official')
    with open(path) as f:
        p = yaml.safe_load(f)['/**']['ros__parameters']
    assert _pose(p, 'hand_right_open', 'hand_right')['positions'] == [0.7854]


def test_no_hand_removes_the_side():
    p = _fit({'left': 'none', 'right': 'en02_op'})
    poses = p['controller_poses']
    assert 'hand_left' not in poses['poses']['initial_pose']['groups_name']
    assert 'hand_left_open' not in poses['poses']['poses_name']
    assert 'hand_left_grip' not in poses['blends']['blends_name']


def test_floating_config_gets_the_hand_presets():
    path = hand_config.fit_device(os.path.join(SHARE, 'config', 'floating', 'quest.yaml'), SHARE,
                                  {'left': 'en02_op', 'right': 'en02_op'}, 'lab')
    with open(path) as f:
        p = yaml.safe_load(f)['/**']['ros__parameters']
    assert _pose(p, 'initial_pose', 'hand_right')['positions'][2] == 1.57   # l_mcp: 2-finger
    assert p['controller_poses']['blends']['blends_name'] == ['hand_right_grip', 'hand_left_grip']


@pytest.mark.parametrize('left,right', [('en02_op', 'en02_op'), ('yubi', 'en02_op'), ('yubi', 'yubi'),
                                        ('none', 'yubi')])
def test_fitted_presets_match_the_descriptor(left, right):
    desc = rdp.try_load('sobit_home', args={'hand_left_type': left, 'hand_right_type': right})
    if desc is None:
        pytest.skip('sobit_home descriptor not installed')
    path = hand_config.fit_device(QUEST, SHARE, {'left': left, 'right': right}, 'lab')
    rdp.validate_device(desc, rdp.read_params(path))
