"""Mode18 pelvis height and optional ground-relative pitch before bounded IK."""
from __future__ import annotations

import math
import numpy as np
from scipy.spatial.transform import Rotation


STEALTH_PELVIS_LIFT_M = .02


def configure_pipeline(pipeline, lift_m=STEALTH_PELVIS_LIFT_M, pitch_deg=None):
    """Straighten through the existing bounded IK, keeping its foot targets.

    Change fresh X2 targets before the normal retarget solve. With a pitch
    target, the pelvis, torso and upper landmarks tilt together; the hip,
    knee and ankle joints fit the original world-space foot targets. Native
    G1 context and contact timing remain unchanged. None retains native pitch;
    zero requests a level pelvis. Positive pitch leans the pelvis forward.
    """
    from sonic_g1_retarget_x2_planner import Reference

    if isinstance(lift_m, bool) or not math.isfinite(lift_m) or not 0. <= lift_m <= .03:
        raise ValueError('Stealth pelvis lift must be finite in [0, 0.03] m')
    if pitch_deg is not None and (isinstance(pitch_deg, bool)
            or not math.isfinite(pitch_deg) or not -10. <= pitch_deg <= 10.):
        raise ValueError('Stealth pelvis pitch must be finite in [-10, 10] degrees')
    engine = pipeline.planner.engine
    original_targets = engine.targets
    state = dict(active=False)

    def raised_targets(qpos, dt):
        target = original_targets(qpos, dt)
        if not state['active']:
            return target
        lift = float(lift_m)
        if lift:
            target['root'][:, 2] += lift
            # Upper landmarks follow the pelvis; knees lie between the raised
            # hips and unchanged feet and retain a soft, half-height target.
            target['elbows'][:, :, 2] += lift
            target['wrists'][:, :, 2] += lift
            target['knees'][:, :, 2] += .5*lift
        if pitch_deg is not None:
            native_rot = Rotation.from_matrix(target['root_rot'])
            angles = native_rot.as_euler('xyz')
            angles[:, 1] = math.radians(pitch_deg)
            pelvis_rot = Rotation.from_euler('xyz', angles)
            delta = (pelvis_rot * native_rot.inv()).as_matrix()
            target['root_quaternion'] = pelvis_rot.as_quat()[:, [3, 0, 1, 2]]
            target['root_rot'] = pelvis_rot.as_matrix()
            target['torso_rot'] = delta @ target['torso_rot']
            origin = target['root'][:, None, :]
            for name in ('elbows', 'wrists'):
                target[name] = origin + np.einsum('tij,tkj->tki', delta, target[name]-origin)
        return target

    engine.targets = raised_targets
    base = getattr(pipeline, 'reference_base', Reference)

    class HigherStealthReference(base):
        def _motion_intent(self, intent):
            intent = super()._motion_intent(intent)
            state['active'] = intent.mode == 18 and intent.moving
            return intent

    pipeline.reference_base = HigherStealthReference
    pipeline.metadata['simulation_stealth_stance'] = dict(
        pelvis_lift_target_m=lift_m, native_planner_mode=18,
        scope='original local simulation; moving mode18 legs only',
        method='raise pelvis/landmark targets before existing bounded retarget IK',
        foot_targets='original positions, rotations and contacts',
        limits='original joint bounds and reference velocity/acceleration limits')
    if pitch_deg is not None:
        pipeline.metadata['stealth_pelvis_pitch'] = dict(
            target_deg=float(pitch_deg), frame='ground-relative pitch; positive forward',
            native_planner_mode=18, moving_only=True,
            method='set pelvis orientation before the existing bounded IK solve',
            heading_and_roll='native yaw and roll retained',
            upper_body='torso and upper landmarks follow pelvis; waist styling remains independent',
            foot_targets='original world-space positions, rotations and contacts',
            zero_speed='ordinary startup standing reference',
            dynamic_tracking_tested=False)
