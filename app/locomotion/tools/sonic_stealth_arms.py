"""Opt-in arm and waist styles for the original SONIC simulator."""
from __future__ import annotations

from dataclasses import dataclass, fields
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from sonic_x2_policy import MUJOCO_JOINT_NAMES


CYCLE_SECONDS = 4.
# Shorten travel with the period: d(scale*f(t/scale))/dt keeps the original
# nine-second gesture's angular speed instead of rushing to horizontal.
AMPLITUDE_SCALE = CYCLE_SECONDS / 9.
RAISE_SECONDS = 4. * AMPLITUDE_SCALE
HOLD_SECONDS = .5 * AMPLITUDE_SCALE
LOWER_SECONDS = 4. * AMPLITUDE_SCALE
PAUSE_SECONDS = .5 * AMPLITUDE_SCALE
HALF_CYCLE = CYCLE_SECONDS / 2
WAIST_YAW_SWING_RAD = math.radians(10.)
SHOULDER_LINE_TILT_RAD = math.radians(5.)
WAIST_PITCH_TARGET_RAD = math.radians(0.)
LANDED_TORSO_ENTRY_SECONDS = .4
MODE24_UPPER_REFERENCE = Path(__file__).resolve().parents[1] / 'config/mode24_upper_reference.json'


def _smooth(value):
    x = np.clip(value, 0., 1.)
    return x**3 * (10. + x * (-15. + 6. * x))


def raise_weights(elapsed):
    """Speed-preserving partial raises, with opposite left/right phases."""
    times = np.asarray(elapsed, dtype=np.float64)
    if not np.isfinite(times).all() or np.any(times < -1e-9):
        raise ValueError('Arm timing must be finite and nonnegative')
    phase = np.maximum(times, 0.) % CYCLE_SECONDS
    left = (_smooth(phase / RAISE_SECONDS)
            * (1. - _smooth((phase - RAISE_SECONDS - HOLD_SECONDS) / LOWER_SECONDS)))
    return AMPLITUDE_SCALE * np.stack((left, 1. - left), axis=-1)


class AlternatingArms:
    """Coordinate arms and waist yaw/roll before the existing constraints."""

    def __init__(self, robot, held_arm=None):
        if held_arm not in (None, 'left', 'right'):
            raise ValueError('Held arm must be left or right')
        self.held_arm = held_arm
        model = robot.model
        self.indices = np.array([[7 + MUJOCO_JOINT_NAMES.index(side + '_' + name + '_joint')
            for name in ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
                         'wrist_yaw', 'wrist_pitch', 'wrist_roll')]
            for side in ('left', 'right')])
        self.waist = [int(model.joint('waist_' + axis + '_joint').qposadr[0])
                      for axis in ('yaw', 'pitch', 'roll')]
        self.waist_yaw_bounds = np.array(model.joint('waist_yaw_joint').range)
        self.waist_roll_bounds = np.array(model.joint('waist_roll_joint').range)
        # Use the fixed shoulder mounting frames from this X2 model.
        self.mounts = [Rotation.from_quat(model.body_quat[
            model.body(side + '_shoulder_pitch_link').id][[1, 2, 3, 0]])
            for side in ('left', 'right')]
        self.arm_mounts = []
        self.wrist_offsets = []
        self.wrist_bounds = []
        for side in ('left', 'right'):
            joints = [model.joint(side + '_' + name + '_joint') for name in
                      ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
                       'wrist_yaw', 'wrist_pitch', 'wrist_roll')]
            mounts = [Rotation.from_quat(model.body_quat[int(joint.bodyid[0])][[1, 2, 3, 0]])
                      for joint in joints]
            if not all(np.allclose(joint.axis, axis) for joint, axis in
                       zip(joints, np.eye(3)[[1, 0, 2, 1, 2, 1, 0]])):
                raise ValueError('Palm-down arms require the X2 Y/X/Z/Y/Z/Y/X arm axes')
            offset = mounts[5].as_euler('ZYX')
            if abs(offset[2]) > 1e-8 or np.linalg.norm(mounts[6].as_rotvec()) > 1e-8:
                raise ValueError('Palm-down arms require aligned X2 wrist pitch/roll mounts')
            self.arm_mounts.append(mounts[:5])
            self.wrist_offsets.append(offset)
            self.wrist_bounds.append(np.array([joint.range for joint in joints[4:]]))

    def _before_roll_rotation(self, poses):
        return (Rotation.from_quat(poses[:, [4, 5, 6, 3]])
                * Rotation.from_euler('z', poses[:, self.waist[0], None])
                * Rotation.from_euler('y', poses[:, self.waist[1], None]))

    def _torso_rotation(self, poses):
        return (self._before_roll_rotation(poses)
                * Rotation.from_euler('x', poses[:, self.waist[2], None]))

    def _constrain_wrist_angles(self, before, angles, side):
        bounds = self.wrist_bounds[side]
        return np.clip(angles, bounds[:, 0], bounds[:, 1])

    def _palms_down(self, poses, torso, forward, sides=(0, 1)):
        """Aim each palm normal at world -Z and its fingers horizontally forward.

        In the X2 hand meshes, left palm is local -Y, right palm is local +Y;
        both hands' fingers extend along local -Z. Use the complete arm chain
        so elbow flexion and native body lean do not tilt the palms.
        """
        for side in sides:
            sign = (1., -1.)[side]
            before = torso
            for index, axis in enumerate(('y', 'x', 'z', 'y')):
                before = (before * self.arm_mounts[side][index]
                          * Rotation.from_euler(axis, poses[:, self.indices[side, index], None]))
            before = before * self.arm_mounts[side][4]
            target = np.zeros((len(poses), 3, 3))
            target[:, :, 1] = [0., 0., sign]
            target[:, :, 2] = -forward
            target[:, :, 0] = np.cross(target[:, :, 1], target[:, :, 2])
            angles = (before.inv() * Rotation.from_matrix(target)).as_euler('ZYX')
            angles -= self.wrist_offsets[side]
            poses[:, self.indices[side, 4:]] = self._constrain_wrist_angles(before, angles, side)

    def _apply_arm_pose(self, poses, torso, forward, weights):
        for side, sign in enumerate((1., -1.)):
            # The fixed pose lets the opposite arm hang alongside the torso.
            low = np.array([0., -sign * .03, 0.,
                            -.2 if self.held_arm else -math.pi / 2, 0., 0., 0.])
            high = np.tile(low, (len(poses), 1))
            high[:, 3] = -.2
            direction = (torso * self.mounts[side]).inv().apply(forward)
            high[:, 0] = np.arctan2(-direction[:, 0], -direction[:, 2]) + .1
            high[:, 1] = np.arcsin(np.clip(direction[:, 1], -1., 1.))
            poses[:, self.indices[side]] = low + weights[:, side, None] * (high - low)

    def _prepare_upper_body(self, poses, weights):
        pass

    def _apply_waist_pose(self, poses, weights):
        waist_swing = WAIST_YAW_SWING_RAD * (weights[:, 1] - weights[:, 0])
        waist_target = waist_swing if self.held_arm else poses[:, self.waist[0]] + waist_swing
        poses[:, self.waist[0]] = np.clip(waist_target, *self.waist_yaw_bounds)
        if not self.held_arm:
            before_roll = self._before_roll_rotation(poses).as_matrix()
            a, b = before_roll[:, 2, 1], before_roll[:, 2, 2]
            tilt = SHOULDER_LINE_TILT_RAD * (weights[:, 1] - weights[:, 0])
            roll = (np.arcsin(np.clip(np.sin(tilt) / np.maximum(np.hypot(a, b), 1e-9), -1., 1.))
                    - np.arctan2(a, b))
            poses[:, self.waist[2]] = np.clip(roll, *self.waist_roll_bounds)

    def apply(self, qpos, elapsed, fps=30.):
        """Style one horizon using uniform time or an explicit paused clock."""
        poses = np.array(qpos, dtype=np.float64, copy=True)
        if (poses.ndim != 2 or poses.shape[1] != 38 or not len(poses)
                or not np.isfinite(poses).all()
                or not np.allclose(np.linalg.norm(poses[:, 3:7], axis=1), 1., atol=1e-3)
                or not math.isfinite(fps) or fps <= 0.):
            raise ValueError('Alternating arms need finite X2 poses, unit quaternions and positive FPS')
        times = np.asarray(elapsed, dtype=np.float64)
        if times.ndim == 0:
            times = float(times) + np.arange(len(poses)) / fps
        if times.shape != (len(poses),) or np.any(np.diff(times) < -1e-9):
            raise ValueError('Arm clock must have one nondecreasing time per pose')
        weights = raise_weights(times)
        if self.held_arm:
            weights[:] = [1., 0.] if self.held_arm == 'left' else [0., 1.]
        self._prepare_upper_body(poses, weights)
        native_torso = self._torso_rotation(poses)
        # Horizontal forward direction: compensate the native torso's lean
        # with the shoulders. Keep this direction from before the waist swing
        # so the raised hand still reaches along the original walking heading.
        forward = native_torso.apply(np.tile([1., 0., 0.], (len(poses), 1)))
        forward[:, 2] = 0.
        length = np.linalg.norm(forward, axis=1)
        if np.any(length < 1e-6):
            raise ValueError('Alternating front raises require a nonvertical torso forward axis')
        forward /= length[:, None]
        self._apply_waist_pose(poses, weights)
        torso = self._torso_rotation(poses)
        self._apply_arm_pose(poses, torso, forward, weights)
        palm_sides = (('left', 'right').index(self.held_arm),) if self.held_arm else (0, 1)
        self._palms_down(poses, torso, forward, sides=palm_sides)
        return poses


class Mode24ArmSwap(AlternatingArms):
    """Mirror the complete mode24 upper body above an independent leg gait.

    The recorded source includes waist, both arms and head. Add cyclic yaw and
    shoulder dip, with waist pitch held at the requested pelvis-relative angle.
    No extra runtime planner inference is needed.
    """

    def __init__(self, robot, waist_pitch_rad=WAIST_PITCH_TARGET_RAD):
        self._initialize_waist(robot, waist_pitch_rad)
        source = json.loads(MODE24_UPPER_REFERENCE.read_text())
        names = list(MUJOCO_JOINT_NAMES[12:])
        if source.get('version') != 1 or source.get('joint_names') != names:
            raise ValueError('Mode24 upper reference must include all 19 X2 waist/arm/head joints')
        self.original_upper = np.asarray(source['position_rad'], dtype=np.float64)
        self.source_torso_zyx = np.asarray(source['torso_relative_root_heading_zyx_rad'], dtype=np.float64)
        if (self.original_upper.shape != (19,) or self.source_torso_zyx.shape != (3,)
                or not np.isfinite(self.original_upper).all() or not np.isfinite(self.source_torso_zyx).all()):
            raise ValueError('Mode24 upper reference must contain finite joint and torso poses')
        mirrored = []
        for name in names:
            opposite = ('right_' + name[5:] if name.startswith('left_') else
                        'left_' + name[6:] if name.startswith('right_') else name)
            sign = -1. if name.endswith(('yaw_joint', 'roll_joint')) else 1.
            mirrored.append(sign * self.original_upper[names.index(opposite)])
        self.mirrored_upper = np.asarray(mirrored)

    def _initialize_waist(self, robot, waist_pitch_rad):
        """Shared waist fitting setup, independent of the arm pose source."""
        if isinstance(waist_pitch_rad, bool) or not math.isfinite(waist_pitch_rad):
            raise ValueError('Waist pitch must be a finite angle')
        self.waist_pitch_requested_rad = float(waist_pitch_rad)
        super().__init__(robot)
        self.waist_bounds = np.array([robot.model.joint('waist_'+axis+'_joint').range
                                     for axis in ('yaw', 'pitch', 'roll')])

    @property
    def waist_pitch_target_rad(self):
        return float(np.clip(self.waist_pitch_requested_rad, *self.waist_bounds[1]))

    def _prepare_upper_body(self, poses, weights):
        amount = weights[:, 0, None] / AMPLITUDE_SCALE
        poses[:, 19:] = self.original_upper + amount * (self.mirrored_upper - self.original_upper)

    def _apply_waist_pose(self, poses, weights):
        root = Rotation.from_quat(poses[:, [4, 5, 6, 3]])
        root_yaw = root.as_euler('ZYX')[:, 0]
        difference = weights[:, 1] - weights[:, 0]
        mirror = difference / AMPLITUDE_SCALE
        yaw, pitch, roll = self.source_torso_zyx
        target = Rotation.from_euler('ZYX', np.c_[
            root_yaw + yaw * mirror + WAIST_YAW_SWING_RAD * difference,
            np.full(len(poses), pitch),
            roll * mirror + SHOULDER_LINE_TILT_RAD * difference])
        # Retain the mirrored yaw and request the configured waist pitch
        # relative to the pelvis, within the effective joint limits.
        local = (root.inv() * target).as_euler('ZYX')
        local[:, 1] = self.waist_pitch_target_rad
        poses[:, self.waist] = np.clip(local, self.waist_bounds[:, 0], self.waist_bounds[:, 1])
        # Refit shoulder height after changing pitch, so the requested shoulder
        # dip remains in world coordinates even with the requested waist pitch.
        before_roll = self._before_roll_rotation(poses).as_matrix()
        a, b = before_roll[:, 2, 1], before_roll[:, 2, 2]
        tilt = roll * mirror + SHOULDER_LINE_TILT_RAD * difference
        fitted_roll = (np.arcsin(np.clip(np.sin(tilt) / np.maximum(np.hypot(a, b), 1e-9), -1., 1.))
                       - np.arctan2(a, b))
        poses[:, self.waist[2]] = np.clip(fitted_roll, *self.waist_bounds[2])

    def _apply_arm_pose(self, poses, torso, forward, weights):
        # The full mirrored joint template was installed before torso fitting.
        pass

    def _fit_landed_waist(self, poses, yaw, pitch, tilt):
        """Fit world heading/shoulder tilt with a prescribed pelvis-local pitch.

        Freezing waist joints would still turn the chest with the walking
        pelvis. Solve yaw from the torso forward axis instead; waist roll then
        retains the shoulder-line elevation. Effective joint bounds still win.
        """
        root = Rotation.from_quat(poses[:, [4, 5, 6, 3]])
        pitch = np.clip(pitch, *self.waist_bounds[1])
        matrix = root.as_matrix()
        normal = np.c_[-np.sin(yaw), np.cos(yaw), np.zeros(len(poses))]
        a = np.einsum('ni,ni->n', normal, matrix[:, :, 0])
        b = np.einsum('ni,ni->n', normal, matrix[:, :, 1])
        c = np.tan(pitch) * np.einsum('ni,ni->n', normal, matrix[:, :, 2])
        local_yaw = np.arctan2(b, a) - np.arccos(np.clip(
            c / np.maximum(np.hypot(a, b), 1e-12), -1., 1.))
        local_yaw = np.arctan2(np.sin(local_yaw), np.cos(local_yaw))
        poses[:, self.waist[0]] = np.clip(local_yaw, *self.waist_bounds[0])
        poses[:, self.waist[1]] = pitch
        before_roll = self._before_roll_rotation(poses).as_matrix()
        a, b = before_roll[:, 2, 1], before_roll[:, 2, 2]
        roll = (np.arcsin(np.clip(np.sin(tilt) / np.maximum(np.hypot(a, b), 1e-9), -1., 1.))
                - np.arctan2(a, b))
        poses[:, self.waist[2]] = np.clip(roll, *self.waist_bounds[2])

    def apply_landed(self, qpos, elapsed, facing_yaw, initial_pose, initial_heading, fps=50.,
                     *, cycle_seconds=CYCLE_SECONDS, entry_elapsed=None):
        """Keep torso gestures in the supplied phase, independent of pelvis sway.

        Heading commands still steer normally. When the supplied clock stops,
        chest yaw and shoulder dip retain their current values; pelvis-local
        pitch retains the requested angle after the first landed entry.
        Natural walking pitch and the downstream joint constraints remain.
        """
        if (isinstance(cycle_seconds, bool) or not math.isfinite(cycle_seconds)
                or cycle_seconds <= 0.):
            raise ValueError('Landed upper-body cycle must be finite and positive')
        times = np.asarray(elapsed, dtype=np.float64)
        if times.ndim == 0:
            times = float(times) + np.arange(len(qpos)) / fps
        phase_times = times * (CYCLE_SECONDS/cycle_seconds)
        poses = self.apply(qpos, phase_times, fps)
        entry = np.asarray(times if entry_elapsed is None else entry_elapsed, dtype=np.float64)
        if entry.ndim == 0:
            entry = float(entry) + np.arange(len(poses))/fps
        if (entry.shape != (len(poses),) or not np.isfinite(entry).all()
                or np.any(entry < -1e-9) or np.any(np.diff(entry) < -1e-9)):
            raise ValueError('Landed torso entry needs one nonnegative monotonic time per pose')
        heading = np.broadcast_to(np.asarray(facing_yaw, dtype=np.float64), (len(poses),))
        initial = np.asarray(initial_pose, dtype=np.float64)
        if (initial.shape != (38,) or not np.isfinite(initial).all()
                or not np.isfinite(heading).all() or not math.isfinite(initial_heading)):
            raise ValueError('Landed torso requires a finite entry pose and heading')
        initial_torso = self._torso_rotation(initial[None])
        initial_yaw = initial_torso.as_euler('ZYX')[0, 0]
        offset = math.atan2(math.sin(initial_yaw-initial_heading),
                            math.cos(initial_yaw-initial_heading))
        initial_tilt = math.asin(float(np.clip(initial_torso.as_matrix()[0, 2, 1], -1., 1.)))
        weights = raise_weights(phase_times)
        difference = weights[:, 1] - weights[:, 0]
        mirror = difference / AMPLITUDE_SCALE
        # Entry uses separate progress time, independent of gesture frequency.
        alpha = _smooth(entry / LANDED_TORSO_ENTRY_SECONDS)
        target_offset = self.source_torso_zyx[0]*mirror + WAIST_YAW_SWING_RAD*difference
        target_tilt = self.source_torso_zyx[2]*mirror + SHOULDER_LINE_TILT_RAD*difference
        self._fit_landed_waist(poses,
            heading + offset + alpha*(target_offset-offset),
            initial[self.waist[1]] + alpha*(self.waist_pitch_target_rad-initial[self.waist[1]]),
            initial_tilt + alpha*(target_tilt-initial_tilt))
        forward = np.c_[np.cos(heading), np.sin(heading), np.zeros(len(poses))]
        self._palms_down(poses, self._torso_rotation(poses), forward)
        return poses

    def _constrain_wrist_angles(self, before, angles, side):
        bounds = self.wrist_bounds[side]
        adjusted = np.array(angles, copy=True)
        pitch = np.clip(angles[:, 1], *bounds[1])
        limited = np.abs(pitch - angles[:, 1]) > 1e-10
        if np.any(limited):
            # A flat palm still has one free horizontal heading. At the pitch
            # limit, use that freedom instead of tilting the palm by clipping.
            offset = self.wrist_offsets[side]
            normal = before[limited].inv().apply([0., 0., -1.])
            effective_pitch = pitch[limited] + offset[1]
            wanted_yaw = angles[limited, 0] + offset[0]
            azimuth = np.arctan2(normal[:, 1], normal[:, 0])
            radius = np.linalg.norm(normal[:, :2], axis=1)
            spread = np.arccos(np.clip(np.tan(effective_pitch) * normal[:, 2]
                                      / np.maximum(radius, 1e-12), -1., 1.))
            candidates = azimuth[:, None] + spread[:, None] * [1., -1.]
            delta = candidates - wanted_yaw[:, None]
            delta = np.arctan2(np.sin(delta), np.cos(delta))
            yaw = wanted_yaw + np.take_along_axis(
                delta, np.argmin(np.abs(delta), axis=1)[:, None], axis=1)[:, 0]
            local = Rotation.from_euler('z', -yaw).apply(normal)
            palm_sign = (-1., 1.)[side]
            roll = np.arctan2(palm_sign * local[:, 2] / np.cos(effective_pitch),
                              palm_sign * local[:, 1])
            adjusted[limited] = np.c_[yaw - offset[0], pitch[limited], roll]
        return np.clip(adjusted, bounds[:, 0], bounds[:, 1])


class BentElbowArms(Mode24ArmSwap):
    """Original mode18 bent-elbow raises with gait-aware waist/palm fitting."""

    def __init__(self, robot, waist_pitch_rad=WAIST_PITCH_TARGET_RAD):
        self._initialize_waist(robot, waist_pitch_rad)
        # Reuse waist/palm fitting without loading a mode24 upper template.
        self.source_torso_zyx = np.zeros(3)

    def _prepare_upper_body(self, poses, weights):
        # Retain the native mode18 head; fit the waist and arms below.
        pass

    def _apply_arm_pose(self, poses, torso, forward, weights):
        AlternatingArms._apply_arm_pose(self, poses, torso, forward, weights)


def configure_pipeline(pipeline, held_arm=None, waist_pitch_deg=None):
    """Compose with the simulation's existing reference hooks and constraints."""
    from sonic_g1_retarget_x2_planner import G1Intent, Reference, RAW_FPS

    if waist_pitch_deg is not None:
        if held_arm:
            raise ValueError('Configurable waist pitch requires alternating stealth arms')
        if isinstance(waist_pitch_deg, bool) or not math.isfinite(waist_pitch_deg):
            raise ValueError('Waist pitch must be finite degrees')
    pitch_rad = WAIST_PITCH_TARGET_RAD if waist_pitch_deg is None else math.radians(waist_pitch_deg)
    robot = pipeline.planner.engine.dst
    arms = (AlternatingArms(robot, held_arm=held_arm) if held_arm else
            BentElbowArms(robot, waist_pitch_rad=pitch_rad))
    limits = getattr(getattr(pipeline, 'processor', None), 'limits', None)
    if limits is not None:
        index = arms.waist[2] - 7
        arms.waist_roll_bounds = np.array([limits.lower[index], limits.upper[index]])
        if isinstance(arms, Mode24ArmSwap):
            indices = np.asarray(arms.waist) - 7
            arms.waist_bounds = np.column_stack([limits.lower[indices], limits.upper[indices]])
    held_yaw_degrees = math.degrees(WAIST_YAW_SWING_RAD) * (-1. if held_arm == 'left' else 1.)
    lower_body_mode = 24 if held_arm else 18
    base = getattr(pipeline, 'reference_base', Reference)

    @dataclass(frozen=True)
    class ArmStyleIntent(G1Intent):
        @property
        def mode(self):
            return lower_body_mode if self.moving else 0

    class AlternatingArmReference(base):
        def _motion_intent(self, intent):
            intent = super()._motion_intent(intent)
            if intent.command.motion_mode == 18:
                # Alternating arms use native mode18 Stealth root/legs. The fixed
                # single-arm entry retains its native zombie root/legs.
                # Retain the selected style, velocity vector and heading so
                # the upper-body hook and stop behavior stay independent.
                return ArmStyleIntent(**{
                    field.name: getattr(intent, field.name) for field in fields(G1Intent)})
            return intent

        def _style_reference(self, qpos, intent):
            self._alternate_stealth_arms = intent.command.motion_mode == 18 and intent.moving
            native = super()._style_reference(qpos, intent)
            # A blended replan already contains the previous waist overlay in
            # its first few frames. Always add this cycle's twist to fresh IK,
            # rather than adding it again to the committed styled reference.
            self._arm_native_waist_yaw = native[:, arms.waist[0]].copy()
            return native

        def _process(self, raw, anchor, incoming_velocity, now):
            if getattr(self, 'defer_stealth_arms', False):
                # A source-clock wrapper applies this overlay once, using
                # its chosen clock after the trajectory has been retimed.
                return super()._process(raw, anchor, incoming_velocity, now)
            active = self._alternate_stealth_arms
            epoch = getattr(self, '_arm_epoch', None)
            if active:
                if epoch is None:
                    epoch = self._arm_epoch = float(now)
                raw = np.array(raw, dtype=np.float64, copy=True)
                raw[:, arms.waist[0]] = self._arm_native_waist_yaw
                raw = arms.apply(raw, now - epoch, fps=RAW_FPS)
            else:
                self._arm_epoch = None
            result = super()._process(raw, anchor, incoming_velocity, now)
            if active and self.constraint_reports:
                if held_arm:
                    self.constraint_reports[-1]['stealth_single_arm'] = dict(
                        held_arm=held_arm, fixed_pose=True,
                        lower_body_mode=lower_body_mode,
                        waist_yaw_degrees=held_yaw_degrees,
                        palm_target='raised palm world down; opposite arm hangs with neutral wrist',
                        target='hold one front raise and contralateral waist yaw; native mode24 root and legs')
                else:
                    self.constraint_reports[-1]['stealth_alternating_arms'] = dict(
                        pipeline.metadata['simulation_stealth_alternating_arms'],
                        elapsed_seconds=float(now - epoch), cycle_seconds=CYCLE_SECONDS)
            return result

    pipeline.reference_base = AlternatingArmReference
    pipeline.simulation_stealth_arms = arms
    if held_arm:
        pipeline.metadata['simulation_stealth_single_arm'] = dict(
            enabled=True, selected_mode=18, moving_only=True, held_arm=held_arm, fixed_pose=True,
            lower_body_mode=24, zero_translation_mode=0,
            scope='original SONIC local simulation; arms and waist yaw before constraints',
            waist_yaw_degrees=held_yaw_degrees,
            waist_yaw_frame='pelvis; opposite raised arm; preserve mode24 root/legs and commanded heading',
            palm_target='raised palm world down; fingers horizontally forward',
            lowered_pose='opposite arm hangs down; small elbow bend; neutral wrist')
        return
    pipeline.metadata['simulation_stealth_alternating_arms'] = dict(
        enabled=True, selected_mode=18, moving_only=True,
        lower_body_mode=lower_body_mode, zero_translation_mode=0,
        scope='original SONIC local simulation; complete upper body before constraints',
        cycle_seconds=CYCLE_SECONDS, raise_seconds=RAISE_SECONDS, hold_seconds=HOLD_SECONDS,
        lower_seconds=LOWER_SECONDS, pause_seconds=PAUSE_SECONDS,
        phase_offset_degrees=180, phase_offset_seconds=HALF_CYCLE,
        upper_body_source_mode=18, arm_profile='bent-elbow alternating front raises',
        upper_body_components='procedural arms and waist; native mode18 head',
        upper_body_reference='mode18 bent-elbow front raises; native head reference',
        lowered_elbow_rad=-math.pi/2, raised_elbow_template_rad=-.2,
        torso_target='contralateral waist yaw and shoulder dip; configurable pelvis-relative pitch',
        waist_pitch_policy='fixed angle relative to pelvis; clipped to effective joint limits',
        waist_pitch_requested_deg=math.degrees(arms.waist_pitch_requested_rad),
        waist_pitch_target_rad=arms.waist_pitch_target_rad,
        torso_source_zyx_rad=arms.source_torso_zyx.tolist(),
        waist_amplitude_scale=AMPLITUDE_SCALE,
        speed_policy='smooth bent-elbow alternating raises; retain publisher arm limit',
        waist_yaw_peak_degrees=math.degrees(WAIST_YAW_SWING_RAD)*AMPLITUDE_SCALE,
        shoulder_line_peak_tilt_degrees=math.degrees(SHOULDER_LINE_TILT_RAD)*AMPLITUDE_SCALE,
        shoulder_line_direction='higher arm side lower; world tilt target; waist roll joint limits retained',
        waist_yaw_direction='opposite raised arm; preserve mode18 root/legs and commanded heading',
        palm_target='world down; fingers horizontal, with heading freedom at wrist pitch limits',
        arm_endpoints='upper arm beside body and elbow at 90 degrees when lowered; partial front raise',
        target='mode18 bent-elbow alternating arms with coordinated waist and shoulders')
