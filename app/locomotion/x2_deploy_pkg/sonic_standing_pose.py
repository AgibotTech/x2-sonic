"""Reviewed numeric standing poses; no pickle loader or robot side effects."""
from __future__ import annotations

from copy import deepcopy
import hashlib
from pathlib import Path

import numpy as np

STANDING_POSES = {
    'g1teleop-v3': {
        'asset': 'x2_deploy_pkg/standing_poses/kplanner_idle_anchor_g1teleop_v3.npz',
        'sha256': '249cd5e0bbf7b7054cc352c88df70bb74f9dcb91e1fb9a7f2be1870867581bb5',
        'source_filename': 'kplanner_idle_anchor_g1teleop_v3.pkl',
        'source_sha256': '7c52ebf3168b56f01c1cf317572686f48a157debc5291b7381fa113c5e1a73c9',
        'source_frame': 0,
        # qfrc_bias at the reviewed anchor, zero qvel, author v16 MJCF.
        # These are nominal gravity loads for preparation, not measured torque.
        'preparation_bias_model_sha256': '31d954e36439f4a60a8bcd34690d9eb438b0a464e8113614a158fe46b9852187',
        'preparation_gravity_bias_nm': {
            'left_shoulder_roll_joint': .9872960998687557,
            'right_shoulder_roll_joint': -.7253840916312635,
        },
        'preparation_boundary_clearance_rad': .005,
    },
}
STANDING_POSE_CHOICES = ('reference', *STANDING_POSES)
ROOT = Path(__file__).resolve().parents[1]


def load_standing_pose(profile, joint_names, joint_limits):
    """Return an attainable root-WXYZ/MJ-order pose and its provenance.

    The source uses float32 for joints exactly on a model boundary. Correct
    only numerical roundoff (<=1e-6 rad); a meaningful excursion is rejected.
    This selects a reference pose, never the trained observation/action offset.
    """
    if profile not in STANDING_POSES:
        raise ValueError(f'Unknown standing pose: {profile}')
    specification = STANDING_POSES[profile]
    path = ROOT / specification['asset']
    if hashlib.sha256(path.read_bytes()).hexdigest() != specification['sha256']:
        raise ValueError(f'Standing pose checksum mismatch: {profile}')
    with np.load(path, allow_pickle=False) as data:
        if tuple(data['joint_names'].tolist()) != tuple(joint_names):
            raise ValueError('Standing pose joint ordering mismatch')
        if str(data['quaternion_order']) != 'wxyz':
            raise ValueError('Standing pose must use a root WXYZ quaternion')
        if (str(data['source_sha256']) != specification['source_sha256']
                or int(data['source_frame']) != specification['source_frame']):
            raise ValueError('Standing pose provenance mismatch')
        pose = np.asarray(data['qpos'], dtype=np.float64).copy()
    if pose.shape != (38,) or not np.isfinite(pose).all():
        raise ValueError('Standing pose must contain 38 finite values')
    if not np.isclose(np.linalg.norm(pose[3:7]), 1., rtol=0., atol=1e-6):
        raise ValueError('Standing pose must have a unit root quaternion')
    limits = np.asarray(joint_limits, dtype=np.float64)
    if (len(joint_names) != 31 or limits.shape != (31, 2)
            or not np.isfinite(limits).all() or np.any(limits[:, 0] > limits[:, 1])):
        raise ValueError('Invalid standing pose joint limits')
    bounded = np.clip(pose[7:], limits[:, 0], limits[:, 1])
    excess = np.abs(bounded - pose[7:])
    worst = int(np.argmax(excess))
    if excess[worst] > 1e-6:
        raise ValueError(f'Standing pose outside model joint limits: {joint_names[worst]}; '
                         f'q={pose[7+worst]:.6f} rad, range={limits[worst].tolist()}')
    pose[7:] = bounded
    metadata = dict(deepcopy(specification), profile=profile, pelvis_height_m=float(pose[2]),
                    model_roundoff_correction_rad=float(excess[worst]),
                    preparation_source='fixed_anchor', heading='measured_pelvis_yaw')
    return pose, metadata


def standing_preparation_target(pose, profile, joint_names, preparation_kp):
    """Make the boundary arms attainable under the unchanged preparation PD.

    A target exactly at the shoulder stop with KP=20 presses into that stop
    under gravity. Offset only these preparation setpoints by nominal tau/KP
    plus a small inward clearance. The reference/seed and Tracker stay intact;
    the caller still applies model bounds and the existing capture gates.
    """
    specification = STANDING_POSES[profile]
    target = np.asarray(pose, dtype=np.float64)[7:].copy()
    for name, torque in specification['preparation_gravity_bias_nm'].items():
        kp = float(preparation_kp[name])
        if not np.isfinite(kp) or kp <= 0.:
            raise ValueError(f'Standing anchor preparation requires positive KP: {name}')
        index = tuple(joint_names).index(name)
        target[index] += torque/kp + np.sign(torque)*specification['preparation_boundary_clearance_rad']
    return target
