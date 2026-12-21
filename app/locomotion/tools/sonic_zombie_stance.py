"""Small, foot-preserving zombie stance changes for local simulation references."""
from __future__ import annotations

import math
import time

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from x2_retarget import _box_quadratic_step, so3_left_jacobian_inverse


class StanceInfeasible(ValueError):
    """The optional posture cannot fit this horizon inside the joint bounds."""


class _StanceBudgetExceeded(StanceInfeasible):
    """Optional styling must leave compute time for the original Planner."""


class ZombieStance:
    """Lower the pelvis and widen the feet through the twelve leg joints.

    Apply once to fresh IK output, before the existing reference blend and
    position/velocity/acceleration projection. No policy output is biased.
    Foot height and orientation, root heading, and upper-body joints are kept.
    Near hip limits, the pelvis can shift by at most 2 cm along each XY axis.
    """

    max_fit_seconds = .20

    def __init__(self, robot, drop_m=.03, widen_m=.04, bounds=None):
        if (not math.isfinite(drop_m) or not 0. <= drop_m <= .06
                or not math.isfinite(widen_m) or not 0. <= widen_m <= .08):
            raise ValueError('Zombie stance needs drop 0..0.06 m and total widening 0..0.08 m')
        self.robot = robot
        self.drop_m, self.widen_m = float(drop_m), float(widen_m)
        self.legs = tuple(np.asarray([
            robot.joint_names.index(f'{side}_{joint}_joint')
            for joint in ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee', 'ankle_pitch', 'ankle_roll')
        ]) for side in ('left', 'right'))
        self.bounds = np.asarray(robot.limits if bounds is None else bounds, dtype=np.float64)
        if (self.bounds.shape != (len(robot.joint_names), 2)
                or not np.isfinite(self.bounds).all() or np.any(self.bounds[:, 0] >= self.bounds[:, 1])):
            raise ValueError('Zombie stance requires finite ordered joint bounds')
        self.qadr = robot.model.jnt_qposadr[1:]
        self.dofs = robot.model.jnt_dofadr[1:]
        self.reset()

    def reset(self):
        """A new motion may try the requested amplitude again."""
        self.profile_scale = 1.
        self.last_report = None

    def _fit_with_pelvis_shift(self, frame, target_position, target_rotation, root_xy, deadline=math.inf):
        """Use at most 2 cm of pelvis XY freedom near hip abduction limits."""
        robot, model, data = self.robot, self.robot.model, self.robot.data
        ids = np.concatenate(self.legs)
        addresses = np.r_[0, 1, self.qadr[ids]]
        lower = np.r_[root_xy - .02, self.bounds[ids, 0]]
        upper = np.r_[root_xy + .02, self.bounds[ids, 1]]
        step_limits = np.r_[.005, .005, np.full(12, .15)]
        position_jac = np.zeros((3, model.nv))
        angular_jac = np.zeros_like(position_jac)
        for iteration in range(21):
            if time.perf_counter() >= deadline:
                raise _StanceBudgetExceeded('Zombie stance optional fit budget exhausted')
            robot.set(frame)
            mujoco.mj_comPos(model, data)
            position, rotation, _ = robot.foot_pose()
            delta_position = target_position - position
            delta_angle = Rotation.from_matrix(rotation @ target_rotation.transpose(0, 2, 1)).as_rotvec()
            position_error = float(np.linalg.norm(delta_position, axis=1).max())
            angle_error = float(np.linalg.norm(delta_angle, axis=1).max())
            if (position_error < 2e-5 and angle_error < 1e-4) or iteration == 20:
                break
            jacobian, error = np.zeros((14, 14)), np.zeros(14)
            for side, leg in enumerate(self.legs):
                row, col = 6 * side, 2 + 6 * side
                mujoco.mj_jac(model, data, position_jac, angular_jac, position[side], robot.feet[side])
                jacobian[row:row + 3, :2] = position_jac[:, :2]
                jacobian[row:row + 3, col:col + 6] = position_jac[:, self.dofs[leg]]
                jacobian[row + 3:row + 6, col:col + 6] = .15 * (
                    so3_left_jacobian_inverse(delta_angle[side]) @ angular_jac[:, self.dofs[leg]])
                error[row:row + 6] = np.r_[delta_position[side], -.15 * delta_angle[side]]
            # Prefer the original root path, using this freedom only when a
            # fixed pelvis cannot satisfy both feet within the leg bounds.
            jacobian[12:, :2] = .02 * np.eye(2)
            error[12:] = .02 * (root_xy - frame[:2])
            step, converged, _ = _box_quadratic_step(
                jacobian.T @ jacobian + 1e-7 * np.eye(14), -jacobian.T @ error,
                np.maximum(lower - frame[addresses], -step_limits),
                np.minimum(upper - frame[addresses], step_limits))
            if not converged:
                raise StanceInfeasible('Zombie stance bounded pelvis/leg step did not converge')
            frame[addresses] = np.clip(frame[addresses] + step, lower, upper)
        return position_error, angle_error, iteration

    def apply(self, qpos, motion_mode):
        result = np.array(qpos, dtype=np.float64, copy=True)
        if (result.ndim != 2 or result.shape[1] != self.robot.model.nq
                or not np.isfinite(result).all()
                or np.any(np.abs(np.linalg.norm(result[:, 3:7], axis=1) - 1.) > 1e-3)):
            raise ValueError('Zombie stance requires finite poses with unit root quaternions')
        if motion_mode != 24 or not (self.drop_m or self.widen_m):
            self.reset()
            return result
        failures = []
        deadline = time.perf_counter() + self.max_fit_seconds
        # Keep one amplitude over the complete fresh horizon. Once reduced,
        # retain that ceiling until the next motion. A horizon with no feasible
        # change can use the original pose, then retry the smallest amplitude.
        scales = [value for value in (1., .5, .25) if value <= self.profile_scale]
        for scale in scales:
            try:
                fitted, report = self._apply_profile(result, self.drop_m * scale, self.widen_m * scale,
                                                     deadline=deadline)
            except _StanceBudgetExceeded as error:
                failures.append(str(error))
                break
            except StanceInfeasible as error:
                failures.append(str(error))
                continue
            self.profile_scale = scale
            self.last_report = dict(report, requested_pelvis_drop_m=self.drop_m,
                requested_stance_total_widen_m=self.widen_m, profile_scale=scale,
                attempts=len(failures) + 1, feasibility_failures=failures,
                status='applied' if scale == 1. else 'reduced')
            return fitted
        # This feature is an optional change to an already valid Planner pose.
        # Leave an infeasible posture change out of this horizon, then let the
        # normal blend and final projection enforce the original motion bounds.
        # Invalid inputs and errors outside the optional fit still propagate.
        self.profile_scale = .25
        self.last_report = dict(frames=len(result), pelvis_drop_m=0., stance_total_widen_m=0.,
            requested_pelvis_drop_m=self.drop_m, requested_stance_total_widen_m=self.widen_m,
            profile_scale=0., attempts=len(failures), feasibility_failures=failures,
            status='original_reference')
        return result

    def _apply_profile(self, qpos, drop_m, widen_m, *, deadline=math.inf):
        result = np.array(qpos, dtype=np.float64, copy=True)
        robot, model, data = self.robot, self.robot.model, self.robot.data
        position_jac = np.zeros((3, model.nv))
        angular_jac = np.zeros_like(position_jac)
        max_position = max_angle = 0.
        max_iterations = 0
        max_pelvis_shift = 0.
        for frame in result:
            if time.perf_counter() >= deadline:
                raise _StanceBudgetExceeded('Zombie stance optional fit budget exhausted')
            root_xy = frame[:2].copy()
            robot.set(frame)
            target_position, target_rotation, _ = robot.foot_pose()
            target_position, target_rotation = target_position.copy(), target_rotation.copy()
            w, x, y, z = frame[3:7]
            heading = math.atan2(2. * (w*z + x*y), 1. - 2. * (y*y + z*z))
            outward = .5 * widen_m * np.array([-math.sin(heading), math.cos(heading), 0.])
            target_position[0] += outward
            target_position[1] -= outward
            frame[2] -= drop_m
            for ids in self.legs:
                # A nearly straight knee has almost no first-order vertical
                # leverage. Seed the flexed branch so lowering cannot stall
                # against the knee's extension bound at faster gait phases.
                bend = max(0., .2 - frame[self.qadr[ids[3]]]) if drop_m else 0.
                frame[self.qadr[ids[[0, 3, 4]]]] += bend * np.array([-.5, 1., -.5])
                frame[self.qadr[ids]] = np.clip(frame[self.qadr[ids]], *self.bounds[ids].T)
            # Each foot has six independent leg coordinates. The original IK
            # pose selects the knee-bending branch of the damped local solve.
            for iteration in range(13):
                if time.perf_counter() >= deadline:
                    raise _StanceBudgetExceeded('Zombie stance optional fit budget exhausted')
                robot.set(frame)
                mujoco.mj_comPos(model, data)
                position, rotation, _ = robot.foot_pose()
                delta_position = target_position - position
                delta_angle = Rotation.from_matrix(rotation @ target_rotation.transpose(0, 2, 1)).as_rotvec()
                position_error = float(np.linalg.norm(delta_position, axis=1).max())
                angle_error = float(np.linalg.norm(delta_angle, axis=1).max())
                if (position_error < 2e-5 and angle_error < 1e-4) or iteration == 12:
                    break
                for side, ids in enumerate(self.legs):
                    dofs, adr = self.dofs[ids], self.qadr[ids]
                    mujoco.mj_jac(model, data, position_jac, angular_jac,
                                  position[side], robot.feet[side])
                    orientation = so3_left_jacobian_inverse(delta_angle[side]) @ angular_jac[:, dofs]
                    jacobian = np.vstack([position_jac[:, dofs], .15 * orientation])
                    error = np.r_[delta_position[side], -.15 * delta_angle[side]]
                    lower = np.maximum(self.bounds[ids, 0] - frame[adr], -.15)
                    upper = np.minimum(self.bounds[ids, 1] - frame[adr], .15)
                    step, converged, _ = _box_quadratic_step(
                        jacobian.T @ jacobian + 1e-6 * np.eye(6), -jacobian.T @ error, lower, upper)
                    if not converged:
                        raise StanceInfeasible('Zombie stance bounded leg step did not converge')
                    frame[adr] = np.clip(frame[adr] + step, *self.bounds[ids].T)
            if position_error > 2e-5 or angle_error > 1e-4:
                position_error, angle_error, extra = self._fit_with_pelvis_shift(
                    frame, target_position, target_rotation, root_xy, deadline)
                iteration += extra
            if position_error > .002 or angle_error > .01:
                raise StanceInfeasible(f'Zombie stance foot IK did not converge: {position_error:.4f} m, {angle_error:.4f} rad')
            max_position = max(max_position, position_error)
            max_angle = max(max_angle, angle_error)
            max_iterations = max(max_iterations, iteration)
            max_pelvis_shift = max(max_pelvis_shift, float(np.max(np.abs(frame[:2] - root_xy))))
        report = dict(frames=len(result), pelvis_drop_m=drop_m,
            stance_total_widen_m=widen_m, foot_error_max_m=max_position,
            foot_angle_error_max_rad=max_angle, max_iterations=max_iterations,
            pelvis_xy_shift_max_m=max_pelvis_shift)
        return result, report


def configure_pipeline(pipeline, drop_m, widen_m):
    """Attach after Tracker-specific styling; hardware callers omit this option."""
    from sonic_g1_retarget_x2_planner import Reference

    limits = pipeline.processor.limits
    stance = ZombieStance(pipeline.planner.engine.dst, drop_m, widen_m,
                          np.column_stack([limits.lower, limits.upper]))
    base = getattr(pipeline, 'reference_base', Reference)

    class StanceReference(base):
        def _style_reference(self, qpos, intent):
            if not getattr(self, '_stance_started', False):
                stance.reset()
                self._stance_started = True
                self._stance_scale = 1.
            result = stance.apply(super()._style_reference(qpos, intent), intent.command.motion_mode)
            report = stance.last_report
            if report is not None and report['profile_scale'] != self._stance_scale:
                print('Planner zombie stance adjusted: scale='+str(report['profile_scale'])+
                    '; pelvis drop='+str(report['pelvis_drop_m'])+' m; feet total widen='+
                    str(report['stance_total_widen_m'])+' m; reason='+
                    (report['feasibility_failures'][-1] if report['feasibility_failures'] else 'feasible reference'),flush=True)
                self._stance_scale = report['profile_scale']
            return result

    pipeline.reference_base = StanceReference
    pipeline.simulation_zombie_stance = stance
    pipeline.metadata['simulation_zombie_stance'] = dict(pelvis_drop_m=drop_m,
        stance_total_widen_m=widen_m, scope='mode24 fresh motion references before blending and constraints',
        infeasible_policy='reduce whole-horizon amplitude; use original reference if no feasible change fits')
