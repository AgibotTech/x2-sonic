"""A relaxed left arm for selected mode24 in the original local simulator."""
from __future__ import annotations

import numpy as np

from sonic_x2_policy import MUJOCO_JOINT_NAMES


# Match the hanging arm in the existing single-arm simulation style: upper
# arm beside the torso, slight elbow flexion, neutral wrist coordinates.
LEFT_ARM_REST_TARGETS = dict(zip(
    ('left_' + name + '_joint' for name in (
        'shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
        'wrist_yaw', 'wrist_pitch', 'wrist_roll')),
    (0., -.03, 0., -.2, 0., 0., 0.)))
LEFT_ARM_QPOS_INDICES = np.array([
    7 + MUJOCO_JOINT_NAMES.index(name) for name in LEFT_ARM_REST_TARGETS])


def relaxed_left_arm(qpos):
    """Return a reference copy with only the seven left-arm joints changed."""
    result = np.array(qpos, dtype=np.float64, copy=True)
    if (result.ndim != 2 or result.shape[1] != 7 + len(MUJOCO_JOINT_NAMES)
            or not np.isfinite(result).all()):
        raise ValueError('Relaxed left arm requires finite (N, 38) reference poses')
    result[:, LEFT_ARM_QPOS_INDICES] = tuple(LEFT_ARM_REST_TARGETS.values())
    return result


def configure_pipeline(pipeline):
    """Style fresh IK before the normal blend and joint constraints."""
    from sonic_g1_retarget_x2_planner import Reference

    base = getattr(pipeline, 'reference_base', Reference)

    class RelaxedLeftArmReference(base):
        def _style_reference(self, qpos, intent):
            result = super()._style_reference(qpos, intent)
            return relaxed_left_arm(result) if intent.command.motion_mode == 24 else result

    pipeline.reference_base = RelaxedLeftArmReference
    pipeline.metadata['simulation_zombie_left_arm_relaxed'] = dict(
        enabled=True, selected_mode=24,
        scope='original SONIC local simulation; fresh references before blend and constraints',
        posture='left arm beside torso; slight elbow flexion; neutral wrist',
        joint_targets_rad=LEFT_ARM_REST_TARGETS.copy())
