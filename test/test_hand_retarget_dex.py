"""dex backend (hand_retarget_dex) on the synthetic hand; skipped without dex_retargeting."""

import os
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from hand_retarget_core import synthetic_hand  # noqa: E402, I100

try:
    from hand_retarget_dex import DexRetargeter, import_dex  # noqa: E402

    import_dex()
except Exception as e:  # pragma: no cover
    pytest.skip(f'dex_retargeting unavailable: {e}', allow_module_level=True)

CFG = os.path.join(os.path.dirname(__file__), '..', 'config', 'hands', 'dex', 'en02_op.yaml')
_cache = {}


def dex(side):
    if side not in _cache:
        _cache[side] = DexRetargeter(yaml.safe_load(open(CFG)), side)
    r = _cache[side]
    r.set_mode('3finger')
    return r


def settle(r, hand, n=5):
    for _ in range(n):  # warm start from the previous solution, as in the 30 Hz loop
        out = r(hand)
    return out


def pinch_gap(r, hand):
    names, q, _ = settle(r, hand)
    tips = r.fingertips(names, q)
    thumb, index = r.problems[r.mode]['fingers'][:2]
    return np.linalg.norm(tips[thumb] - tips[index])


@pytest.mark.parametrize('side', ['right', 'left'])
def test_pinch_closes_the_robot_thumb_on_the_index_finger(side):
    r = dex(side)
    assert pinch_gap(r, synthetic_hand(0.0, side)) > 0.04  # open hand: tips apart
    assert pinch_gap(r, synthetic_hand(0.7, side)) < 0.01  # human pinch < project_dist: tips meet


@pytest.mark.parametrize('side', ['right', 'left'])
def test_output_is_within_limits_and_gear_held_by_mode(side):
    r = dex(side)
    model = r.model
    for mode, gear in (('3finger', 0.7853), ('2finger', 1.5707)):
        r.set_mode(mode)
        names, q, _ = settle(r, synthetic_hand(0.5, side))
        assert names[0].endswith('finger_l_mcp_joint')
        assert q[0] == pytest.approx(gear if side == 'right' else -gear)
        for n, v in zip(names, q):
            j = model.joints[model.getJointId(n)].idx_q
            assert model.lowerPositionLimit[j] - 1e-6 <= v <= model.upperPositionLimit[j] + 1e-6


def test_independent_of_hand_pose_in_space():
    r = dex('right')
    hand = synthetic_hand(0.6, 'right')
    a, b, c = 0.7, -0.4, 1.1
    rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    rx = np.array([[1, 0, 0], [0, np.cos(c), -np.sin(c)], [0, np.sin(c), np.cos(c)]])
    _, q0, _ = settle(r, hand)
    _, q1, _ = settle(r, hand @ (rz @ ry @ rx).T + [0.3, -0.2, 0.9])
    assert np.max(np.abs(np.array(q0) - q1)) < 0.01


def test_index_and_middle_follow_the_mirrored_finger_layout():
    # right hand: human index -> robot r finger, left hand: -> l (from the URDF geometry, thumb on
    # the palm side)
    assert dex('right').problems['3finger']['fingers'][1].endswith('finger_r_tip_link')
    assert dex('left').problems['3finger']['fingers'][1].endswith('finger_l_tip_link')


def test_left_and_right_behave_the_same():
    for g in (0.0, 0.3, 0.7):
        assert pinch_gap(dex('left'), synthetic_hand(g, 'left')) == pytest.approx(
            pinch_gap(dex('right'), synthetic_hand(g, 'right')), abs=0.005
        )
