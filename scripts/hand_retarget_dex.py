"""dex-retargeting (DexPilot) backend for hand_retarget (multi-finger hands, EN02-OP).

Same interface as hand_retarget_core.HandRetargeter: names(), set_mode(), __call__(positions).
The hand-only URDF comes from the hand description package's standalone xacro. Human and robot
hands both get a frame from geometry (x toward the fingertips, z toward the palm / thumb side),
so no axis convention is hard-coded: human points -> human palm frame -> robot hand frame (FK at
the mode's reference pose) -> DexPilot.
Needs `pip install --user dex_retargeting` (pin, nlopt, torch); import_dex() handles the clash
with ROS Jazzy's eigenpy. Not for 1-DoF grippers (YUBI): DexPilot / vector terms also match
directions, so the rules pinch map fits them better.
"""

import ctypes
import os
import site
import subprocess
import sys
import tempfile

from hand_retarget_core import human_features, per_side
import numpy as np

# XR Hands (Wrist, Palm, Thumb 2-5, Index 6-10, Middle 11-15, Ring 16-20, Little 21-25)
# -> MediaPipe 21 (wrist 0, tips 4 8 12 16 20)
XR_TO_MP = [0, 2, 3, 4, 5, 7, 8, 9, 10, 12, 13, 14, 15, 17, 18, 19, 20, 22, 23, 24, 25]


def import_dex():
    """Import pinocchio + dex_retargeting from the user site (cmeel wheels, numpy 2).

    ROS Jazzy's eigenpy (numpy 1 build) comes first on PYTHONPATH / LD_LIBRARY_PATH, so preload
    the cmeel libraries and keep /opt/ros out of sys.path while importing. libpinocchio and
    libcoal matter once ros-jazzy-pinocchio is installed (sobits_wbc needs it): mixing the two
    builds works at first and then corrupts the heap at exit.
    """
    if 'pinocchio' not in sys.modules:
        prefix = os.path.join(site.getusersitepackages(), 'cmeel.prefix')
        # each library after the ones it needs
        for name in ('eigenpy', 'coal', 'pinocchio_default', 'pinocchio_collision',
                     'pinocchio_parsers'):
            lib = os.path.join(prefix, 'lib', f'lib{name}.so')
            if os.path.exists(lib):
                ctypes.CDLL(lib, mode=ctypes.RTLD_GLOBAL)
        saved = list(sys.path)
        py = os.path.join(
            prefix,
            'lib',
            f'python{sys.version_info.major}.{sys.version_info.minor}',
            'site-packages',
        )
        sys.path = [py] + [p for p in sys.path if '/opt/ros/' not in p]
        try:
            import pinocchio  # noqa: F401
        finally:
            sys.path = saved
    from dex_retargeting.retargeting_config import RetargetingConfig

    return sys.modules['pinocchio'], RetargetingConfig


def frame(x_dir, z_hint):
    """Return a 3x3 with columns x, y, z: x along x_dir, z along z_hint made orthogonal to x."""
    x = x_dir / np.linalg.norm(x_dir)
    z = z_hint - np.dot(z_hint, x) * x
    z /= np.linalg.norm(z)
    return np.stack([x, np.cross(z, x), z], axis=1)


def human_palm_frame(mp, side):
    """Return the human palm frame: x wrist -> middle MCP, z palmar."""
    x = mp[9] - mp[0]
    n = np.cross(x, mp[5] - mp[17])  # right hand: dorsal, left hand: palmar
    return frame(x, -n if side == 'right' else n)


def build_urdf(spec, side, extra_args=()):
    from ament_index_python.packages import get_package_share_directory

    xacro = os.path.join(get_package_share_directory(spec['package']), spec['xacro'])
    out = os.path.join(
        tempfile.mkdtemp(prefix='hand_retarget_dex_'), f'{spec["package"]}_{side}.urdf'
    )
    subprocess.run(
        ['xacro', xacro, f'side:={side}', *spec.get('args', []), *extra_args, '-o', out],
        check=True,
    )
    return out


class DexRetargeter:
    """DexPilot retargeting for one hand; cfg = config/hands/dex/<hand>.yaml.

    One DexPilot problem per mode: the fixed joints and the robot frame differ.
    """

    def __init__(self, cfg, side, mode=None, urdf=None, xacro_args=()):
        self.pin, RetargetingConfig = import_dex()
        self.side = side
        p = cfg['joint_prefix'].format(side=side)
        self.prefix = p
        self.outputs = [p + j for j in cfg['outputs']]
        self.urdf = urdf or build_urdf(cfg['urdf'], side, xacro_args)
        self.modes = cfg.get('modes') or {'default': {}}
        self.mode = mode or next(iter(self.modes))
        opts = dict(cfg.get('retargeting', {}))
        self.mimics = self._mimic_joints()
        self.model = self.pin.buildModelFromUrdf(self.urdf)
        self.data = self.model.createData()
        idx = [self.model.joints[self.model.getJointId(n)].idx_q for n in self.outputs]
        self.lower, self.upper = (
            self.model.lowerPositionLimit[idx],
            self.model.upperPositionLimit[idx],
        )
        self.problems = {}
        for name, m in self.modes.items():
            thumb, fingers = (
                p + m.get('thumb', cfg['thumb']),
                [p + f for f in m.get('fingers', cfg['fingers'])],
            )
            fixed = {p + j: float(per_side(v, side)) for j, v in (m.get('fixed') or {}).items()}
            self.problems[name] = self._build(
                RetargetingConfig, p + cfg['wrist_link'], thumb, fingers, fixed, opts
            )

    def _build(self, RetargetingConfig, wrist, thumb, fingers, fixed, opts):
        pin = self.pin
        model = pin.buildModelFromUrdf(self.urdf)
        data = model.createData()
        q = pin.neutral(model)
        for name, value in fixed.items():
            q[model.joints[model.getJointId(name)].idx_q] = value
        pin.framesForwardKinematics(model, data, q)
        pos = {
            f: data.oMf[model.getFrameId(f)].translation.copy() for f in [wrist, thumb, *fingers]
        }
        tips = np.array([pos[f] for f in fingers])
        robot = frame(tips.mean(0) - pos[wrist], pos[thumb] - tips.mean(0))
        if len(fingers) > 1:
            # human index lies at -y (right hand) / +y (left hand) of the palm frame: match by side
            y = [np.dot(pos[f] - pos[wrist], robot[:, 1]) for f in fingers]
            fingers = sorted(
                fingers, key=lambda f: y[fingers.index(f)], reverse=self.side == 'left'
            )
        mimic = set() if opts.get('ignore_mimic_joint', False) else set(self.mimics)
        dof = [model.names[i] for i in range(1, model.njoints)]
        target = [j for j in dof if j not in fixed and j not in mimic]
        rc = RetargetingConfig(
            type='dexpilot',
            urdf_path=self.urdf,
            target_joint_names=target,
            wrist_link_name=wrist,
            finger_tip_link_names=[thumb, *fingers],
            scaling_factor=opts.get('scaling_factor', 1.0),
            project_dist=opts.get('project_dist', 0.03),
            escape_dist=opts.get('escape_dist', 0.05),
            ignore_mimic_joint=opts.get('ignore_mimic_joint', False),
            low_pass_alpha=opts.get('low_pass_alpha', -1.0),
        )
        retargeting = rc.build()
        names = retargeting.optimizer.robot.dof_joint_names
        fixed_names = [names[i] for i in retargeting.optimizer.idx_pin2fixed]
        return {
            'retargeting': retargeting,
            'robot_frame': robot,
            'fingers': [thumb, *fingers],
            'fixed_map': fixed,
            'fixed': np.array([fixed[n] for n in fixed_names]),
            'names': names,
            'indices': retargeting.optimizer.target_link_human_indices,
        }

    def _mimic_joints(self):
        """Return {mimic joint: (source, multiplier, offset)} from the generated URDF."""
        import xml.etree.ElementTree as ET

        out = {}
        for j in ET.parse(self.urdf).getroot().iter('joint'):
            m = j.find('mimic')
            if m is not None:
                out[j.get('name')] = (
                    m.get('joint'),
                    float(m.get('multiplier', 1.0)),
                    float(m.get('offset', 0.0)),
                )
        return out

    def fingertips(self, names, q):
        """Return {tip link: position} for the current mode at the given joint values.

        Fixed (mode) and mimic joints are applied.
        """
        pin, model, data = self.pin, self.model, self.data
        prob = self.problems[self.mode]
        values = {**prob['fixed_map'], **dict(zip(names, q))}
        for mimic, (src, mul, off) in self.mimics.items():
            if src in values:
                values[mimic] = mul * values[src] + off
        qq = pin.neutral(model)
        for n, v in values.items():
            qq[model.joints[model.getJointId(n)].idx_q] = v
        pin.framesForwardKinematics(model, data, qq)
        return {f: data.oMf[model.getFrameId(f)].translation.copy() for f in prob['fingers']}

    def set_mode(self, mode):
        if mode not in self.problems:
            raise ValueError(f'unknown mode {mode!r}, have {list(self.problems)}')
        self.mode = mode

    def names(self):
        return list(self.outputs)

    def robot_points(self, positions):
        """Return the 21 human keypoints in the robot hand model frame (wrist at the origin)."""
        mp = np.asarray(positions, dtype=float)[XR_TO_MP]
        local = (mp - mp[0]) @ human_palm_frame(mp, self.side)
        return local @ self.problems[self.mode]['robot_frame'].T

    def __call__(self, positions):
        """Return (joint names, positions [rad], features) like HandRetargeter."""
        prob = self.problems[self.mode]
        pts = self.robot_points(positions)
        idx = prob['indices']
        qpos = prob['retargeting'].retarget(pts[idx[1]] - pts[idx[0]], prob['fixed'])
        full = dict(zip(prob['names'], qpos))
        # SLSQP may overshoot the limits by ~1e-3
        q = np.clip([full[n] for n in self.outputs], self.lower, self.upper)
        return self.names(), [float(v) for v in q], human_features(positions)
