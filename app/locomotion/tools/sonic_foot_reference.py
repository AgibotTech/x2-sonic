"""Preserve retargeted foot geometry while enforcing reference joint limits.

Independent joint smoothing distorts the coordinated hip/knee/ankle motion.
A local task-space fit redistributes that correction across each leg. Every
candidate is projected through the same position/velocity/acceleration bounds;
only a geometric improvement without deeper floor penetration is committed.
"""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path
import time

import mujoco
import numpy as np
from scipy import sparse
from scipy.sparse.linalg import splu
from scipy.spatial.transform import Rotation

from sonic_reference_constraints import (
    JointLimitPostprocessor, _differences, _difference_transpose,
)
from x2_retarget import Robot, so3_left_jacobian_inverse


@lru_cache(maxsize=4)
def _robot(xml):
    # Used only by the serial planning worker. Keep MuJoCo objects out of
    # reference snapshots sent between processes, and reuse them across plans.
    return Robot(xml)


@lru_cache(maxsize=8)
def _normal_matrix(frames):
    difference = sparse.diags(
        [np.ones(frames), -np.ones(frames - 1)], [0, -1],
        shape=(frames, frames), format='csc')
    constraints = sparse.vstack(
        [sparse.eye(frames), difference, difference @ difference], format='csc')
    return sparse.kron(constraints.T @ constraints, sparse.eye(6), format='csc')


def _feet(robot, qpos):
    positions, rotations, clearance = [], [], []
    for frame in qpos:
        robot.set(frame)
        p, r, z = robot.foot_pose()
        positions.append(p.copy())
        rotations.append(r.copy())
        clearance.append(z.copy())
    return np.asarray(positions), np.asarray(rotations), np.asarray(clearance)


def _geometry(target, actual):
    error = np.linalg.norm(actual[0] - target[0], axis=2)
    # Geometry-derived proximity to the floor, not measured support forces.
    near_ground = target[2] < .01
    angles = Rotation.from_matrix(
        (actual[1] @ target[1].transpose(0, 1, 3, 2)).reshape(-1, 3, 3)
    ).magnitude().reshape(error.shape)
    weights = np.where(near_ground, 2., 1.)
    cost = float(np.mean(weights * (error**2 + .01 * angles**2)))
    return cost, {
        'foot_error_mean_m': float(error.mean()),
        'foot_error_max_m': float(error.max()),
        'near_ground_foot_error_mean_m': float(error[near_ground].mean()) if near_ground.any() else None,
        'floor_penetration_max_m': float(max(0., -actual[2].min())),
    }


class FootAwarePostprocessor(JointLimitPostprocessor):
    """Bounded Gauss-Newton/ADMM leg fit followed by exact feasible projection.

The first pose, incoming joint velocity, root trajectory, and all physical
bounds retain their original semantics. No gait phase or contact is invented.
The original joint fit remains the fallback and supplies the upper body.
"""

    def __init__(self, limits, xml, *, preview_solver=None, projection_solver=None):
        super().__init__(limits, preview_solver=preview_solver, projection_solver=projection_solver)
        self.xml = str(Path(xml).resolve())
        robot = _robot(self.xml)
        if tuple(robot.joint_names) != limits.names:
            raise ValueError('foot-fit model joint order differs from reference limits')
        self.legs = tuple(np.array([
            robot.joint_names.index(f'{side}_{joint}_joint')
            for joint in ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee', 'ankle_pitch', 'ankle_roll')
        ]) for side in ('left', 'right'))

    def _bounds(self, desired, dt, incoming, ids):
        frames, limits = len(desired) - 1, self.limits
        shape = (frames, 6)
        lower = np.concatenate([
            np.broadcast_to(limits.lower[ids], shape),
            np.broadcast_to(-limits.velocity[ids] * dt, shape),
            np.broadcast_to(-limits.acceleration[ids] * dt**2, shape),
        ]).copy()
        upper = np.concatenate([
            np.broadcast_to(limits.upper[ids], shape),
            np.broadcast_to(limits.velocity[ids] * dt, shape),
            np.broadcast_to(limits.acceleration[ids] * dt**2, shape),
        ]).copy()
        for bound in (lower, upper):
            bound[frames] += desired[0, 7 + ids]
            bound[2 * frames] += desired[0, 7 + ids] + dt * incoming[ids]
            if frames > 1:
                bound[2 * frames + 1] -= desired[0, 7 + ids]
        return lower, upper

    def _fit(self, desired, current, target, dt, incoming):
        robot = _robot(self.xml)
        frames = len(desired) - 1
        matrices, vectors = [[], []], [[], []]
        for k in range(1, len(desired)):
            robot.set(current[k])
            mujoco.mj_comPos(robot.model, robot.data)
            feet, rotations, _ = robot.foot_pose()
            for side, ids in enumerate(self.legs):
                position = np.zeros((3, robot.model.nv))
                angular = np.zeros_like(position)
                mujoco.mj_jac(robot.model, robot.data, position, angular,
                              feet[side], robot.feet[side])
                dofs = robot.model.jnt_dofadr[ids + 1]
                angle = Rotation.from_matrix(rotations[side] @ target[1][k, side].T).as_rotvec()
                orientation = so3_left_jacobian_inverse(angle) @ angular[:, dofs]
                # 1 cm position or ~2 degrees orientation error is comparable
                # to a 0.1 rad joint correction, rather than an exact contact.
                jacobian = np.vstack([10. * position[:, dofs], 3. * orientation])
                error = np.r_[10. * (target[0][k, side] - feet[side]), -3. * angle]
                matrices[side].append(np.eye(6) + jacobian.T @ jacobian)
                vectors[side].append(desired[k, 7 + ids] + jacobian.T @ (
                    error + jacobian @ current[k, 7 + ids]))
        fitted = current.copy()
        max_residual, iterations = 0., 0
        for side, ids in enumerate(self.legs):
            lower, upper = self._bounds(desired, dt, incoming, ids)
            rho = 100.
            factor = splu(sparse.block_diag(matrices[side], format='csc')
                          + rho * _normal_matrix(frames))
            rhs = np.asarray(vectors[side])
            differences = _differences(current[1:, 7 + ids])
            projected = np.clip(differences, lower, upper)
            dual = np.zeros_like(projected)
            for iteration in range(300):
                position = factor.solve((rhs + rho * _difference_transpose(
                    projected - dual)).ravel()).reshape(frames, 6)
                differences = _differences(position)
                previous = projected
                projected = np.clip(differences + dual, lower, upper)
                dual += differences - projected
                residual = float(np.max(np.abs(differences - projected)))
                if residual < 1e-6 and np.max(np.abs(projected - previous)) < 1e-6:
                    break
            fitted[1:, 7 + ids] = position
            max_residual = max(max_residual, residual)
            iterations += iteration + 1
        return fitted, max_residual, iterations

    def process(self, qpos, dt, initial_velocity):
        start = time.perf_counter()
        baseline, report = super().process(qpos, dt, initial_velocity)
        desired = np.asarray(qpos, dtype=np.float64)
        robot = _robot(self.xml)
        target = _feet(robot, desired)
        cost, before = _geometry(target, _feet(robot, baseline))
        best, after = baseline, before
        accepted, iterations, residual, projection = 0, 0, 0., 0.
        # Avoid extra optimization for an already accurate standing/slow plan.
        if before['foot_error_mean_m'] > .005:
            # One linearization keeps the entire planner/IK/fit job inside
            # the asynchronous worker's 0.5 s lead, including startup motion.
            fitted, residual, iterations = self._fit(
                desired, best, target, dt, np.asarray(initial_velocity))
            candidate = self._project(fitted, dt, initial_velocity)
            candidate_cost, geometry = _geometry(target, _feet(robot, candidate))
            if (candidate_cost < cost and geometry['floor_penetration_max_m'] <=
                    before['floor_penetration_max_m'] + 1e-6):
                best, cost, after = candidate, candidate_cost, geometry
                projection = float(np.max(np.abs(candidate[:, 7:] - fitted[:, 7:])))
                accepted += 1
        report.update(self._report(desired, best, dt, initial_velocity))
        report.update(method='foot_aware_preview_fit', foot_fit_accepted_iterations=accepted,
                      foot_fit_admm_iterations=iterations, foot_fit_residual_rad=residual,
                      foot_fit_projection_max_rad=projection, foot_geometry_before=before,
                      foot_geometry_after=after, conditioning_seconds=time.perf_counter() - start)
        return best, report
