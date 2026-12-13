"""hand_retarget_core without ROS: EN02-OP / YUBI mappings, modes, floating mount angles."""

import math
import os
import sys

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
from hand_retarget_core import (  # noqa: E402, I100
    floating_joints,
    HandRetargeter,
    human_features,
    INDEX,
    intrinsic_xyz_matrix,
    matrix_to_quat,
    PoseFilter,
    rpy_to_matrix,
    synthetic_hand,
    THUMB,
    transform,
)


def cfg(hand):
    with open(os.path.join(HERE, '..', 'config', 'hands', f'{hand}.yaml')) as f:
        return yaml.safe_load(f)


def per_side(v, side):
    return v[side] if isinstance(v, dict) else v


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('grip,key', [(0.0, 'open'), (1.0, 'close')])
def test_en02_open_and_fist_hit_the_srdf_states(side, grip, key):
    c = cfg('en02_op')
    r = HandRetargeter(c, side)
    names, q, _ = r(synthetic_hand(grip, side))
    got = dict(zip(names, q))
    assert got[f'hand_{side}_finger_l_mcp_joint'] == pytest.approx(
        per_side(c['modes']['3finger']['finger_l_mcp_joint'], side)
    )
    for j, spec in c['joints'].items():
        assert got[f'hand_{side}_{j}'] == pytest.approx(per_side(spec[key], side), abs=1e-6), j


def test_en02_half_grip_is_between_open_and_close():
    c = cfg('en02_op')
    _, q, _ = HandRetargeter(c, 'right')(synthetic_hand(0.4, 'right'))
    for (j, spec), v in zip(c['joints'].items(), q[1:]):
        lo, hi = sorted([per_side(spec['open'], 'right'), per_side(spec['close'], 'right')])
        assert lo < v < hi, j


def test_en02_mode_switch_moves_only_the_switching_gear():
    r = HandRetargeter(cfg('en02_op'), 'left')
    _, q3, _ = r(synthetic_hand(0.3, 'left'))
    r.set_mode('2finger')
    _, q2, _ = r(synthetic_hand(0.3, 'left'))
    assert q2[0] == pytest.approx(-1.5707) and q3[0] == pytest.approx(-0.7853)
    assert q2[1:] == pytest.approx(q3[1:])
    with pytest.raises(ValueError):
        r.set_mode('4finger')


@pytest.mark.parametrize(
    'dist,expected', [(0.10, 0.94), (0.085, 0.94), (0.05, 0.94 * 0.5), (0.01, 0.0)]
)
def test_yubi_pinch_distance_maps_linearly(dist, expected):
    p = np.zeros((26, 3))
    p[THUMB[3]] = [0.1, 0.0, 0.0]
    p[INDEX[4]] = [0.1, dist, 0.0]
    names, q, _ = HandRetargeter(cfg('yubi'), 'right')(p)
    assert names == ['right_right_finger_joint']
    assert q[0] == pytest.approx(expected, abs=1e-6)


def test_yubi_open_override_for_the_official_build():
    p = np.zeros((26, 3))
    p[INDEX[4]] = [0.0, 0.2, 0.0]
    _, q, _ = HandRetargeter(
        cfg('yubi'), 'left', overrides={'right_finger_joint': {'open': 0.7854}}
    )(p)
    assert q[0] == pytest.approx(0.7854)


def test_synthetic_hand_pinches_as_it_closes():
    d = [human_features(synthetic_hand(g))['pinch'] for g in (0.0, 0.5, 1.0)]
    assert d[0] > d[1] > d[2]


def test_floating_joints_invert_the_mount_chain():
    rng = np.random.default_rng(0)
    for _ in range(200):
        a = rng.uniform([-math.pi, -1.5, -math.pi], [math.pi, 1.5, math.pi])
        t = transform(rng.uniform(-1, 1, 3), intrinsic_xyz_matrix(*a))
        j = floating_joints(t)
        assert j[:3] == pytest.approx(list(t[:3, 3]))
        assert intrinsic_xyz_matrix(*j[3:]) == pytest.approx(t[:3, :3], abs=1e-9)


def test_floating_joints_unwrap_toward_the_previous_angles():
    t = transform([0, 0, 0], intrinsic_xyz_matrix(math.pi - 0.01, 0.0, 0.0))
    j = floating_joints(t, previous=[0, 0, 0, -math.pi + 0.02, 0, 0])
    assert j[3] == pytest.approx(-math.pi - 0.01)


@pytest.mark.parametrize(
    'trigger,expected', [(0.0, 0.94), (0.5, 0.47), (1.0, 0.0), (1.7, 0.0), (-1.0, 0.94)]
)
def test_yubi_trigger_grip_is_linear_and_clamped(trigger, expected):
    names, q = HandRetargeter(cfg('yubi'), 'right').grip(trigger)
    assert names == ['right_right_finger_joint']
    assert q[0] == pytest.approx(expected)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_en02_trigger_grip_ends_match_the_fist_and_open_maps(side):
    r = HandRetargeter(cfg('en02_op'), side)
    for grip in (0.0, 1.0):
        names, q_hand, _ = r(synthetic_hand(grip, side))
        names_g, q_grip = r.grip(grip)
        assert names_g == names and q_grip[0] == q_hand[0]   # gear held per mode in both
    _, q2 = HandRetargeter(cfg('en02_op'), side, mode='2finger').grip(0.5)
    assert abs(q2[0]) == pytest.approx(1.5707)


def test_en02_op_floating_mount_closes_along_the_fingers_thumb_toward_the_palm():
    align = cfg('en02_op')['floating_mount_rpy']
    for side, sy in (('right', 1.0), ('left', -1.0)):
        r = rpy_to_matrix(*align[side])   # as hand_retarget builds it
        # closing direction (-y right, +y left, mount frame) -> along the fingers; thumb c (+x) -> palm (-z)
        assert np.allclose(r @ [0.0, -sy, 0.0], [1.0, 0.0, 0.0], atol=1e-4)
        assert np.allclose(r @ [1.0, 0.0, 0.0], [0.0, 0.0, -1.0], atol=1e-4)


def test_yubi_floating_mount_upright_with_the_palms_facing():
    align = cfg('yubi')['floating_mount_rpy']
    for side, roll in (('right', math.pi / 2), ('left', -math.pi / 2)):
        palms_in = intrinsic_xyz_matrix(roll, 0, 0)   # palm toward the other hand, thumb up
        assert np.allclose(palms_in @ intrinsic_xyz_matrix(*align[side]), np.eye(3), atol=1e-4)


def test_en02_op_floating_mount_puts_the_fist_on_the_pinch_point():
    c = cfg('en02_op')
    for side, sy in (('right', 1.0), ('left', -1.0)):
        # meeting point of the EN02-OP fist tips in its mount frame (URDF FK): 121 mm toward -y (right)
        meet = np.array([-0.0068, -0.1215 * sy, 0.0])
        r = rpy_to_matrix(*c['floating_mount_rpy'][side])
        in_wrist = np.array(c['floating_mount_xyz'][side]) + r @ meet
        h = synthetic_hand(1.0, side)
        assert np.linalg.norm(in_wrist - (h[THUMB[-1]] + h[INDEX[-1]]) / 2) < 0.006


def test_pose_filter_tracks_the_pose_and_keeps_the_quaternion_sign():
    f = PoseFilter(0.5)
    a = transform([0.0, 0.0, 1.0], rpy_to_matrix(0.0, 0.0, 0.0))
    p, q = f(a)
    assert np.allclose(p, [0, 0, 1]) and np.allclose(q, [0, 0, 0, 1])
    b = transform([0.2, 0.0, 1.0], rpy_to_matrix(0.0, 0.0, math.pi))
    for _ in range(40):
        p, q = f(b)
    assert np.allclose(p, [0.2, 0, 1], atol=1e-6)
    assert np.allclose(np.abs(q), np.abs(matrix_to_quat(b[:3, :3])), atol=1e-6)
    assert np.isclose(np.linalg.norm(q), 1.0)
    f.reset()
    assert np.allclose(f(a)[0], [0, 0, 1])
