"""End effector per arm for the teleop launch files: config/hands/<hand>.yaml fitted into a device yaml.

A robot whose descriptor declares hand_<side>_type (SOBIT HOME) gets each side's controller presets (initial_pose,
hand_<side>_open / _close groups) from that hand's config, and jog mappings of joints the hand lacks are dropped;
hand none removes the side's hand mappings. The device yaml keeps only the bindings (buttons, axes, blends).
"""

import os
import tempfile

import yaml

SIDES = ('left', 'right')
HANDS = ('en02_op', 'yubi', 'none')


def load(share, hand, variant=None):
    """config/hands/<hand>.yaml with the variant's joint values applied (yubi: yubi_model lab | official)."""
    with open(os.path.join(share, 'config', 'hands', f'{hand}.yaml')) as f:
        cfg = yaml.safe_load(f)
    for joint, values in ((cfg.get('variants') or {}).get(variant) or {}).items():
        cfg['joints'][joint].update(values)
    return cfg


def _value(cfg, joint, v, side):
    if isinstance(v, str):  # 'open' / 'close': the joint's own value
        v = cfg['joints'][joint][v]
    return float(v[side] if isinstance(v, dict) else v)


def joint_names(cfg, side):
    """Every joint of the hand on that side (mode joints, retargeted joints, preset joints)."""
    prefix = cfg['joint_prefix'].format(side=side)
    names = [j for m in (cfg.get('modes') or {}).values() for j in m] + list(cfg['joints'])
    names += [j for p in (cfg.get('poses') or {}).values() for j in p]
    return list(dict.fromkeys(prefix + j for j in names))


def preset(cfg, side, name):
    """{joints_name, positions} of the hand's preset `name` (initial / open / close)."""
    prefix = cfg['joint_prefix'].format(side=side)
    items = list(cfg['poses'][name].items())
    return {'joints_name': [prefix + j for j, _ in items],
            'positions': [_value(cfg, j, v, side) for j, v in items]}


def _prune(block, list_key, names):
    if not block or list_key not in block:
        return
    for n in names:
        block.pop(n, None)
    block[list_key] = [n for n in block[list_key] if n not in names]
    if not block[list_key]:
        del block[list_key]


def _drop_empty(d):  # rcl's params parser rejects empty maps ({})
    for k in list(d):
        if isinstance(d[k], dict):
            _drop_empty(d[k])
            if not d[k]:
                del d[k]


def fit_device(device_yaml, share, hands=None, variant=None, retarget_sides=()):
    """Path of a copy of the device yaml for these hands ({side: hand | 'none'}; None: the robot has no hand types).

    Retargeted sides lose their Joy hand mappings (grip blend, toggle, open / close, jog); presets keep the hand.
    """
    with open(device_yaml) as f:
        doc = yaml.safe_load(f)
    params = doc['/**']['ros__parameters']
    poses = params.get('controller_poses', {})
    for side in SIDES:
        hand, group = (hands or {}).get(side), f'hand_{side}'
        if side in retarget_sides or hand == 'none':
            _prune(poses.get('blends'), 'blends_name', [f'{group}_grip'])
            _prune(poses.get('cycles'), 'cycles_name', [f'{group}_toggle'])
            _prune(poses.get('poses'), 'poses_name', [f'{group}_open', f'{group}_close'])
            _prune(params.get('controller_joints'), 'groups_name', [group])
        if hand is None:
            continue
        for name, block in (poses.get('poses') or {}).items():
            if not isinstance(block, dict) or group not in (block.get('groups_name') or []):
                continue
            if hand == 'none':
                _prune(block, 'groups_name', [group])
                continue
            cfg = load(share, hand, variant)
            key = name[len(group) + 1:] if name.startswith(group + '_') else name.removesuffix('_pose')
            if key not in (cfg.get('poses') or {}):
                raise RuntimeError(f'config/hands/{hand}.yaml has no preset {key!r} (pose {name})')
            block[group] = preset(cfg, side, key)
        jog = (params.get('controller_joints') or {}).get(group)
        if hand != 'none' and jog:
            have = set(joint_names(load(share, hand, variant), side))
            _prune(jog, 'joints_name', [j for j in jog.get('joints_name', []) if j not in have])
            if 'joints_name' not in jog:
                _prune(params['controller_joints'], 'groups_name', [group])
    _drop_empty(params)
    out = tempfile.NamedTemporaryFile('w', prefix='sobits_teleop_', suffix='.yaml', delete=False)
    yaml.safe_dump(doc, out)
    out.close()
    return out.name
