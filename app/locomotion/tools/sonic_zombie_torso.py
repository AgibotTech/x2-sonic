"""Upright mode24 torso targets for the original SONIC simulator."""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation


class TorsoLeveler:
    """Cancel pelvis tilt through waist pitch/roll, keeping generated yaw.

    The X2 waist chain is yaw Z, pitch Y, roll X. Correct in world coordinates;
    zero waist angles alone would retain the pelvis lean. Joint bounds stay
    unchanged, including when an extreme pelvis tilt cannot be fully cancelled.
    """

    def __init__(self, robot, bounds):
        model = robot.model
        self.width = model.nq
        self.joints = [model.joint('waist_' + axis + '_joint') for axis in ('yaw', 'pitch', 'roll')]
        self.addresses = np.asarray([int(joint.qposadr[0]) for joint in self.joints])
        for index, joint in enumerate(self.joints):
            body = int(joint.bodyid[0])
            if not np.allclose(joint.axis, np.eye(3)[2 - index]):
                raise ValueError('Upright torso requires the X2 Z/Y/X waist axes')
            if not np.allclose(model.body_quat[body], [1., 0., 0., 0.]):
                raise ValueError('Upright torso requires aligned X2 waist body frames')
            if index and int(model.body_parentid[body]) != int(self.joints[index - 1].bodyid[0]):
                raise ValueError('Upright torso requires the X2 yaw/pitch/roll waist chain')
        ids = [robot.joint_names.index(joint.name) for joint in self.joints]
        self.bounds = np.asarray(bounds, dtype=np.float64)[ids]
        if (self.bounds.shape != (3, 2) or not np.isfinite(self.bounds).all()
                or np.any(self.bounds[:, 0] >= self.bounds[:, 1])):
            raise ValueError('Upright torso needs finite ordered waist bounds')
        self.last_report = None

    def _before_pitch(self, poses):
        base = Rotation.from_quat(poses[:, [4, 5, 6, 3]])
        return base * Rotation.from_euler('z', poses[:, self.addresses[0], None])

    def apply(self, qpos, motion_mode):
        poses = np.array(qpos, dtype=np.float64, copy=True)
        if (poses.ndim != 2 or poses.shape[1] != self.width or not len(poses)
                or not np.isfinite(poses).all()
                or np.any(np.abs(np.linalg.norm(poses[:, 3:7], axis=1) - 1.) > 1e-3)):
            raise ValueError('Upright torso requires finite poses with unit root quaternions')
        self.last_report = None
        if motion_mode != 24:
            return poses
        before_pitch = self._before_pitch(poses)
        matrix = before_pitch.as_matrix()
        pitch = np.arctan2(matrix[:, 2, 0], matrix[:, 2, 2])
        bounded_pitch = np.clip(pitch, *self.bounds[1])
        before_roll = (before_pitch * Rotation.from_euler('y', bounded_pitch[:, None])).as_matrix()
        roll = np.arctan2(-before_roll[:, 2, 1], before_roll[:, 2, 2])
        bounded_roll = np.clip(roll, *self.bounds[2])
        poses[:, self.addresses[1]] = bounded_pitch
        poses[:, self.addresses[2]] = bounded_roll
        self.last_report = dict(target='world upright torso and horizontal shoulder line',
            joint_limited_frames=int(np.count_nonzero((np.abs(pitch - bounded_pitch) > 1e-9)
                                                     | (np.abs(roll - bounded_roll) > 1e-9))))
        return poses

    def report(self, poses):
        rotation = (self._before_pitch(poses)
            * Rotation.from_euler('y', poses[:, self.addresses[1], None])
            * Rotation.from_euler('x', poses[:, self.addresses[2], None]))
        matrix = rotation.as_matrix()
        tilt = np.arccos(np.clip(matrix[:, 2, 2], -1., 1.))
        return dict(torso_tilt_mean_deg=float(np.rad2deg(tilt).mean()),
                    torso_tilt_max_deg=float(np.rad2deg(tilt).max()))


def configure_pipeline(pipeline):
    """Level blended references before the existing joint-rate constraints."""
    from sonic_g1_retarget_x2_planner import Reference

    limits = pipeline.processor.limits
    leveler = TorsoLeveler(pipeline.planner.engine.dst, np.column_stack([limits.lower, limits.upper]))
    base = getattr(pipeline, 'reference_base', Reference)

    class UprightReference(base):
        def _style_reference(self, qpos, intent):
            self._upright_zombie = intent.command.motion_mode == 24
            return super()._style_reference(qpos, intent)

        def _process(self, raw, anchor, incoming_velocity, now):
            if self._upright_zombie:
                raw = leveler.apply(raw, 24)
            result = super()._process(raw, anchor, incoming_velocity, now)
            if self._upright_zombie and self.constraint_reports:
                self.constraint_reports[-1]['zombie_torso_level'] = dict(leveler.last_report, **leveler.report(result))
            return result

    pipeline.reference_base = UprightReference
    pipeline.simulation_zombie_torso = leveler
    pipeline.metadata['simulation_zombie_torso_level'] = dict(enabled=True,
        scope='original SONIC simulation mode24 motion; before joint position/velocity/acceleration constraints',
        target='world upright torso; keep waist yaw, root and arm joints')
