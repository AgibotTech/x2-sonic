"""Offline G1 -> X2 kinematic retargeting (meters, radians, Z-up, wxyz).

Contact labels are estimates from reference geometry, never measured forces.
The solver preserves source root orientation unless an explicit pelvis target
is supplied, fits task-space landmarks, applies hard joint/velocity bounds,
and penalizes support slip and ground penetration.
No physics stepping or claim of dynamic feasibility is made here.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
import math
from pathlib import Path
import runpy
import warnings
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.linalg import LinAlgError, LinAlgWarning, solve as solve_linear
from scipy.linalg.lapack import dlamch, dlange, dpocon, dposv
from scipy.optimize import OptimizeResult, least_squares
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parents[1]
G1_XML = ROOT / "assets/unitree_g1/xmls/g1.xml"
X2_XML = ROOT / "x2_urdf/X2_URDF-v1.3.0/x2_ultra.xml"
X2_URDF = ROOT / "x2_urdf/X2_URDF-v1.3.0/x2_ultra_simple_collision.urdf"
SIDES = ("left", "right")
G1_JOINTS = [
    *(f"{s}_{j}_joint" for s in SIDES for j in
      ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")),
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    *(f"{s}_{j}_joint" for s in SIDES for j in
      ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")),
]


@dataclass(frozen=True)
class Settings:
    contact_height: float = 0.018
    contact_speed: float = 0.18
    contact_angular_speed: float = 0.9
    contact_min_duration: float = 0.07
    clearance: float = 0.002
    velocity_fraction: float = 0.9
    joint_margin: float = 0.003
    root_xy_allowance: float = 0.035
    root_z_allowance: float = 0.09
    max_nfev: int = 65
    foot_error_limit: float = 0.02
    slip_limit: float = 0.02
    penetration_limit: float = 0.003
    self_collision_limit: float = 0.005
    analytic_jacobian: bool = True
    contact_model: str = 'sole'  # Offline compatibility; online player selects rolling.
    contact_point_speed: float = 0.30
    solver: str = 'trf'  # bounded-gn variants are explicit, experimental alternatives.
    native_library_dir: str | None = None


def quat_matrix(q):
    return Rotation.from_quat(np.asarray(q)[..., [1, 2, 3, 0]]).as_matrix()


def matrix_quat(r):
    return Rotation.from_matrix(r).as_quat()[..., [3, 0, 1, 2]]


def skew(vector):
    """Return the matrix K such that K @ x == vector x x."""
    x, y, z = np.asarray(vector, dtype=np.float64)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def so3_left_jacobian_inverse(rotvec):
    """Derivative of log(Exp(delta) Exp(rotvec)) at delta=0."""
    x, y, z = map(float, rotvec)
    xx, yy, zz = x * x, y * y, z * z
    squared = xx + yy + zz
    if not math.isfinite(squared):
        # Preserve invalid propagation to the solver's finite-Jacobian check.
        return np.full((3, 3), np.nan)
    if squared < 1e-10:
        coefficient = 1.0 / 12.0 + squared / 720.0 + squared * squared / 30240.0
    else:
        angle = math.sqrt(squared)
        coefficient = (1.0 - angle / (2.0 * math.tan(angle / 2.0))) / squared
    # K^2 = v v.T - (v.T v) I. Expand the same 3x3 expression directly,
    # avoiding several temporary matrices and NumPy dispatches per task row.
    cx, cy = coefficient * x, coefficient * y
    return np.array([
        [1.0 - coefficient * (yy + zz), cx * y + .5 * z, cx * z - .5 * y],
        [cx * y - .5 * z, 1.0 - coefficient * (xx + zz), cy * z + .5 * x],
        [cx * z + .5 * y, cy * z - .5 * x, 1.0 - coefficient * (xx + yy)],
    ])


def validate_trajectory(q, nq=36):
    q = np.asarray(q, dtype=np.float64).copy()
    if q.ndim != 2 or q.shape[1] != nq or len(q) < 2:
        raise ValueError(f"Expected (T>=2, {nq}) qpos, got {q.shape}")
    if not np.isfinite(q).all():
        raise ValueError("Trajectory contains NaN or Inf")
    norms = np.linalg.norm(q[:, 3:7], axis=1)
    if np.max(np.abs(norms - 1)) > 1e-3:
        raise ValueError("Root quaternions are not unit wxyz quaternions")
    q[:, 3:7] /= norms[:, None]
    for i in range(1, len(q)):
        if np.dot(q[i - 1, 3:7], q[i, 3:7]) < 0:
            q[i, 3:7] *= -1
    return q


def resample(q, source_fps, output_fps):
    """SLERP root orientation; linear joint interpolation cannot overshoot limits.

    Output is uniformly sampled. Drop <one output frame at the end instead of
    changing the declared fps or appending a short, nonuniform final interval.
    IK is solved AFTER resampling, so contact corrections are not interpolated.
    """
    if not np.isfinite([source_fps, output_fps]).all() or min(source_fps, output_fps) <= 0:
        raise ValueError("Frame rates must be finite and positive")
    t0 = np.arange(len(q)) / source_fps
    t = np.arange(int(np.floor(t0[-1] * output_fps + 1e-8)) + 1) / output_fps
    if len(t) < 2:
        raise ValueError("Output sampling leaves fewer than two frames")
    result = np.stack([np.interp(t, t0, q[:, j]) for j in range(q.shape[1])], axis=1)
    result[:, 3:7] = Slerp(t0, Rotation.from_quat(q[:, [4, 5, 6, 3]]))(t).as_quat()[:, [3, 0, 1, 2]]
    return result, t


def segments(mask):
    """Half-open True runs, including runs touching either end."""
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(int)))
    return list(zip(edges[::2], edges[1::2]))


def estimate_contacts(clearance, speed, angular_speed, dt, cfg):
    result = (clearance <= cfg.contact_height) & (speed <= cfg.contact_speed) & (angular_speed <= cfg.contact_angular_speed)
    for side in range(2):
        for a, b in segments(result[:, side]):
            if (b - a) * dt < cfg.contact_min_duration:
                result[a:b, side] = False
    return result


def support_point_speeds(robot, q, dt):
    """Estimate lowest collision-point tangential speeds, including rotation.

    A rotating foot can have a stationary support point even when its sole
    center moves. Use native MuJoCo tangent velocities and analytic Jacobians.
    This is a reference-geometry estimate, not a measured contact force.
    """
    differences = np.zeros((len(q) - 1, robot.model.nv))
    for k in range(len(q) - 1):
        mujoco.mj_differentiatePos(robot.model, differences[k], dt, q[k], q[k + 1])
    velocity = np.vstack([differences[:1], .5 * (differences[:-1] + differences[1:]), differences[-1:]])
    result = np.empty((len(q), 2))
    position_jacobian = np.zeros((3, robot.model.nv))
    rotation_jacobian = np.zeros((3, robot.model.nv))
    for k, frame in enumerate(q):
        robot.set(frame)
        mujoco.mj_comPos(robot.model, robot.data)
        rotations = robot.data.xmat[robot.feet].reshape(2, 3, 3)
        for side, body in enumerate(robot.feet):
            origin = robot.data.xpos[body]
            centers = robot.foot_samples[side] @ rotations[side].T + origin
            heights = centers[:, 2] - robot.foot_radii[side]
            # Admit nearby sole primitives to avoid switching on floating point
            # ties or small toe/heel height differences in the sampled source.
            selected = heights <= heights.min() + .008
            points = centers[selected].copy()
            points[:, 2] -= robot.foot_radii[side][selected]
            # One spatial velocity describes every point on this rigid body.
            # Use the same world-space bottom points as the per-point Jacobian
            # calculation, including the sphere/capsule radius offsets.
            mujoco.mj_jacBody(robot.model, robot.data, position_jacobian,
                              rotation_jacobian, body)
            linear = position_jacobian @ velocity[k]
            angular = rotation_jacobian @ velocity[k]
            point_velocity = linear + np.cross(angular, points - origin)
            result[k, side] = np.linalg.norm(point_velocity[:, :2], axis=1).min()
    return result


class Robot:
    def __init__(self, xml):
        self.path = Path(xml).resolve()
        self.model = m = mujoco.MjModel.from_xml_path(str(self.path))
        self.data = mujoco.MjData(m)
        if m.jnt_type[0] != mujoco.mjtJoint.mjJNT_FREE or np.any(m.jnt_type[1:] != mujoco.mjtJoint.mjJNT_HINGE):
            raise ValueError("Expected one floating base followed by hinge joints")
        self.joint_names = [m.joint(i).name for i in range(1, m.njnt)]
        self.body_names = [m.body(i).name for i in range(1, m.nbody)]
        self.qadr = m.jnt_qposadr[1:].copy()
        self.limits = m.jnt_range[1:].copy()
        if not np.all(m.jnt_limited[1:]):
            raise ValueError("All hinge joints must have position limits")
        self.feet = [m.body(s + "_ankle_roll_link").id for s in SIDES]
        self.foot_samples = []
        self.foot_radii = []
        self.soles = []
        for body in self.feet:
            samples, radii = [], []
            for g in range(m.ngeom):
                if m.geom_bodyid[g] != body or not (m.geom_contype[g] or m.geom_conaffinity[g]):
                    continue
                typ, p, size = m.geom_type[g], m.geom_pos[g], m.geom_size[g]
                if typ == mujoco.mjtGeom.mjGEOM_SPHERE:
                    samples.append(p.copy()); radii.append(size[0])
                elif typ == mujoco.mjtGeom.mjGEOM_CAPSULE:
                    axis = quat_matrix(m.geom_quat[g])[:, 2]
                    for sign in (-1, 1):
                        samples.append(p + sign * size[1] * axis); radii.append(size[0])
                else:
                    raise ValueError("Foot collision geometry must use spheres/capsules; add an explicit adapter for other shapes")
            if not samples:
                raise ValueError("No foot collision primitives found")
            points, radii = np.asarray(samples), np.asarray(radii)
            low, high = (points - radii[:, None]).min(0), (points + radii[:, None]).max(0)
            # Sole center in the ankle frame; distinct from the ankle origin.
            self.soles.append(np.r_[(low[:2] + high[:2]) / 2, low[2]])
            self.foot_samples.append(points); self.foot_radii.append(radii)
        self.soles = np.asarray(self.soles)
        neutral = m.qpos0.copy(); neutral[:3] = 0; neutral[3:7] = [1, 0, 0, 0]; neutral[7:] = 0
        self.set(neutral)
        self.neutral_pos = self.data.xpos.copy()
        self.neutral_rot = self.data.xmat.reshape(-1, 3, 3).copy()
        self.neutral_feet, self.neutral_foot_rot, low = self.foot_pose()
        self.standing_height = -float(low.mean())

    def set(self, q):
        self.data.qpos[:] = q
        mujoco.mj_kinematics(self.model, self.data)

    def body(self, name):
        return self.model.body(name).id

    def foot_pose(self):
        rotations = self.data.xmat[self.feet].reshape(2, 3, 3)
        origins = self.data.xpos[self.feet]
        positions = origins + np.einsum("sij,sj->si", rotations, self.soles)
        low = np.array([np.min((self.foot_samples[s] @ rotations[s].T + origins[s])[:, 2] - self.foot_radii[s]) for s in range(2)])
        return positions, rotations, low

    def sole_height_for_rotation(self, side, rot):
        relative = self.foot_samples[side] - self.soles[side]
        return -float(np.min((relative @ rot.T)[:, 2] - self.foot_radii[side]))

    def sample(self, q):
        pos, rotations, feet, feet_r, heights = [], [], [], [], []
        for frame in q:
            self.set(frame)
            p, r, h = self.foot_pose()
            pos.append(self.data.xpos.copy()); rotations.append(self.data.xmat.reshape(-1, 3, 3).copy())
            feet.append(p); feet_r.append(r.copy()); heights.append(h)
        return dict(body_pos=np.array(pos), body_rot=np.array(rotations), feet=np.array(feet), feet_rot=np.array(feet_r), clearance=np.array(heights))


def velocity_limits(urdf, names):
    root = ET.parse(urdf).getroot()
    joints = {j.attrib['name']: j for j in root.findall('joint') if j.attrib['type'] == 'revolute'}
    if set(joints) != set(names):
        raise ValueError("X2 URDF/MJCF joint-name sets differ")
    limits = np.array([float(joints[n].find('limit').attrib['velocity']) for n in names])
    if not np.isfinite(limits).all() or np.any(limits <= 0):
        raise ValueError('URDF velocity limits must be finite and positive')
    return limits


def name_mapping(source_names, target_names):
    if (len(set(source_names)) != len(source_names)
            or len(set(target_names)) != len(target_names)
            or set(source_names) != set(target_names)):
        raise ValueError("Joint mapping requires equal sets of unique names")
    return np.array([source_names.index(n) for n in target_names], dtype=np.int64)


_SPD_RCOND_EPSILON = dlamch('E')


def _check_spd_status(info):
    if info < 0:
        raise ValueError(f'LAPACK reported an illegal value in {-info}-th argument.')
    if info > 0:
        raise LinAlgError('Matrix is singular.')


def _solve_spd_small(hessian, rhs):
    """Float64 SPD solve with the existing upper-triangle/rcond semantics.

    The QP caller already checks finite inputs. Avoid scipy.linalg.solve's
    general dispatch for these small normal equations while retaining its
    condition estimate, warnings, failure checks and input ownership.
    """
    if hessian.dtype != np.float64 or rhs.dtype != np.float64:
        return solve_linear(hessian, rhs, assume_a='pos', check_finite=False)
    norm = dlange('1', hessian)
    factor, solution, info = dposv(hessian, rhs, lower=0, overwrite_a=0, overwrite_b=0)
    _check_spd_status(info)
    rcond, info = dpocon(factor, norm, uplo='U')
    _check_spd_status(info)
    if rcond < _SPD_RCOND_EPSILON:
        warnings.warn(f'Ill-conditioned matrix (rcond={rcond:.6g}): '
                      'result may not be accurate.', LinAlgWarning, stacklevel=2)
    return solution


def _box_quadratic_step(hessian, gradient, lower, upper):
    """Solve a small strictly convex box QP using a primal active set.

    Minimize g.T@s + .5*s.T@H@s, starting at the feasible zero step.
    Return an explicit convergence flag; an iteration limit is never success.
    """
    if not all(np.isfinite(value).all() for value in (hessian, gradient, lower, upper)):
        raise ValueError('nonfinite bounded IK quadratic problem')
    if np.any(lower > 0) or np.any(upper < 0) or np.any(lower >= upper):
        raise ValueError('bounded IK step must contain zero with nonempty bounds')
    step = np.zeros_like(gradient)
    active = np.zeros(len(step), dtype=np.int8)
    active[step <= lower + 1e-12] = -1
    active[step >= upper - 1e-12] = 1
    for iteration in range(100):
        free, fixed = active == 0, active != 0
        proposal = step.copy()
        if free.all():
            # Avoid copying the full Hessian and multiplying an empty fixed
            # block for the common unconstrained active-set iteration.
            proposal[:] = _solve_spd_small(hessian, -gradient)
            if not np.isfinite(proposal).all():
                raise ValueError('nonfinite bounded IK quadratic step')
            if np.all(proposal >= lower) and np.all(proposal <= upper):
                # There is no blocking/release work when the unconstrained
                # solution is feasible. Keep the same projected KKT check.
                g = gradient + hessian @ proposal
                projected = np.where(
                    ((proposal <= lower + 1e-10) & (g > 0)) |
                    ((proposal >= upper - 1e-10) & (g < 0)), 0.0, g)
                return proposal, bool(np.max(np.abs(projected)) <= 1e-8), iteration + 1
        elif free.any():
            rhs = -gradient[free] - hessian[np.ix_(free, fixed)] @ step[fixed]
            proposal[free] = _solve_spd_small(hessian[np.ix_(free, free)], rhs)
        if not np.isfinite(proposal).all():
            raise ValueError('nonfinite bounded IK quadratic step')
        direction = proposal - step
        hit_times = np.full(len(step), np.inf)
        down = free & (proposal < lower)
        up = free & (proposal > upper)
        hit_times[down] = (lower[down] - step[down]) / direction[down]
        hit_times[up] = (upper[up] - step[up]) / direction[up]
        block = int(np.argmin(hit_times))
        alpha = float(hit_times[block])
        if alpha < 1.0:
            step = np.clip(step + max(0.0, alpha) * direction, lower, upper)
            active[block] = -1 if down[block] else 1
            step[block] = lower[block] if down[block] else upper[block]
            continue
        step = np.clip(proposal, lower, upper)
        g = gradient + hessian @ step
        violations = np.where(active == -1, -g, np.where(active == 1, g, 0.0))
        release = int(np.argmax(violations))
        if violations[release] <= 1e-8:
            projected = np.where(
                ((step <= lower + 1e-10) & (g > 0)) |
                ((step >= upper - 1e-10) & (g < 0)), 0.0, g)
            return step, bool(np.max(np.abs(projected)) <= 1e-8), iteration + 1
        active[release] = 0
    return step, False, 100


def _bounded_gauss_newton(fun, initial, jac, bounds, max_nfev, ftol, xtol, gtol):
    """Bounded damped Gauss-Newton for the small analytic IK problem.

    The same nonlinear residual and hard bounds are evaluated after every
    proposed step. Only decreasing finite costs are accepted. A stalled step
    alone is not reported as convergence. QP failures use TRF with the remaining
    function-evaluation budget, recorded in the returned diagnostics.
    """
    lower, upper = (np.asarray(value, dtype=float) for value in bounds)
    x = np.array(initial, dtype=float, copy=True)
    if (not callable(jac) or max_nfev < 1 or x.ndim != 1
            or lower.shape != x.shape or upper.shape != x.shape
            or not all(np.isfinite(value).all() for value in (x, lower, upper))
            or np.any(lower >= upper) or np.any(x < lower) or np.any(x > upper)):
        raise ValueError('bounded-gn requires analytic Jacobian, finite feasible input and positive budget')

    def residual(value):
        result = np.asarray(fun(value), dtype=float)
        if result.ndim != 1 or not np.isfinite(result).all():
            raise ValueError('nonfinite or invalid bounded IK residual')
        return result

    r = residual(x)
    nfev, njev, qp_iterations, rejected = 1, 0, 0, 0
    cost = float(.5 * (r @ r))
    if not np.isfinite(cost):
        raise ValueError('nonfinite bounded IK cost')
    damping, refresh = 1e-5, True
    success, reason = False, 'evaluation_budget'
    fallback_reason = None
    while nfev < max_nfev:
        if refresh:
            j = np.asarray(jac(x), dtype=float)
            njev += 1
            if j.shape != (len(r), len(x)) or not np.isfinite(j).all():
                raise ValueError('nonfinite or invalid bounded IK Jacobian')
            hessian, gradient = j.T @ j, j.T @ r
            if not np.isfinite(hessian).all() or not np.isfinite(gradient).all():
                raise ValueError('nonfinite bounded IK normal equations')
            projected = np.where(
                ((x <= lower + 1e-10) & (gradient > 0)) |
                ((x >= upper - 1e-10) & (gradient < 0)), 0.0, gradient)
            if np.max(np.abs(projected)) <= gtol:
                success, reason = True, 'projected_gradient'
                break
        regularized = hessian + np.diag(damping * np.maximum(np.diag(hessian), 1e-6))
        try:
            step, solved, iterations = _box_quadratic_step(regularized, gradient, lower-x, upper-x)
        except LinAlgError:
            fallback_reason = 'quadratic_factorization'
            break
        qp_iterations += iterations
        if not solved:
            fallback_reason = 'quadratic_not_converged'
            break
        if np.linalg.norm(step) < xtol * (xtol + np.linalg.norm(x)):
            reason = 'stalled_step'
            break
        predicted = float(-gradient @ step - .5 * step @ hessian @ step)
        if not np.isfinite(predicted) or predicted <= 0:
            fallback_reason = 'nonpositive_predicted_decrease'
            break
        trial = np.clip(x + step, lower, upper)
        next_r = residual(trial)
        nfev += 1
        next_cost = float(.5 * (next_r @ next_r))
        if not np.isfinite(next_cost):
            raise ValueError('nonfinite bounded IK cost')
        decrease = cost - next_cost
        ratio = decrease / predicted
        if not np.isfinite(ratio):
            raise ValueError('nonfinite bounded IK decrease ratio')
        if decrease > 0:
            converged = decrease < ftol * cost and ratio > .25
            x, r, cost, refresh = trial, next_r, next_cost, True
            if ratio > .75:
                damping = max(1e-12, damping * .25)
            if converged:
                success, reason = True, 'relative_cost'
                break
        else:
            rejected += 1
            damping *= 10.
            refresh = False
    if fallback_reason is not None:
        fallback = least_squares(
            residual, x, jac=jac, bounds=(lower, upper), max_nfev=max_nfev-nfev,
            ftol=ftol, xtol=xtol, gtol=gtol)
        x, cost, success = fallback.x, float(fallback.cost), bool(fallback.success)
        nfev += int(fallback.nfev)
        njev += int(fallback.njev)
        reason = 'trf_fallback'
    return OptimizeResult(x=x, cost=cost, success=success, nfev=nfev, njev=njev,
                          termination=reason, qp_iterations=qp_iterations,
                          rejected_trials=rejected, fallback_reason=fallback_reason)


class _FrameLayout:
    """Model indices and task weights shared by the frames of one solve.

    Build per trajectory rather than globally: changes to an engine's active
    joints or wrist targets between calls are still observed immediately.
    Frame-dependent bounds, targets and history remain owned by each problem.
    """

    def __init__(self, retargeter):
        dst = retargeter.dst
        self.active_qpos = np.asarray(dst.qadr[retargeter.active], dtype=np.int32)
        joint_ids = retargeter.active + 1
        self.variable_dofs = np.asarray(
            np.concatenate((np.arange(3), dst.model.jnt_dofadr[joint_ids])), dtype=np.int32)
        self.root_weights = np.array([65.0, 65.0, 22.0])
        self.ids = {
            key: [dst.body(side + suffix) for side in SIDES]
            for key, suffix in [('knees', '_knee_link'), ('elbows', '_elbow_link')]
        }
        self.ids['wrists'] = [dst.body(name) for name in retargeter.target_wrists]
        self.torso = dst.body('torso_link')
        self.landmark_ids = np.asarray(
            self.ids['knees'] + self.ids['elbows'] + self.ids['wrists'], dtype=np.int32)
        self.landmark_weights = np.array([5.0, 5.0, 12.0, 12.0, 24.0, 24.0])[:, None]
        self.landmark_jacobian_blocks = tuple(
            (20 + 3 * index, int(body), float(self.landmark_weights[index, 0]))
            for index, body in enumerate(self.landmark_ids)
        )
        for value in (self.active_qpos, self.variable_dofs, self.root_weights,
                      self.landmark_ids, self.landmark_weights):
            value.flags.writeable = False


class _FrameProblem:
    """One bounded IK frame with matching residual and analytic Jacobian."""

    def __init__(self, retargeter, source_qpos, target, frame, dt, history, layout=None):
        self.retargeter = retargeter
        self.dst = dst = retargeter.dst
        self.cfg = cfg = retargeter.cfg
        self.frame = frame
        self.active = retargeter.active
        layout = _FrameLayout(retargeter) if layout is None else layout
        self.active_qpos = layout.active_qpos
        self.variable_dofs = layout.variable_dofs
        self.variables = len(self.variable_dofs)

        self.base = np.zeros(dst.model.nq)
        root_quaternion = target.get('root_quaternion')
        self.base[3:7] = (source_qpos[3:7] if root_quaternion is None
                          else root_quaternion[frame])
        self.desired_root = target['root'][frame]
        self.target_feet = target['feet'][frame]
        self.target_foot_rot = target['feet_rot'][frame]
        self.target_torso_rot = target['torso_rot'][frame]
        self.target_knees = target['knees'][frame]
        self.target_elbows = target['elbows'][frame]
        self.target_wrists = target['wrists'][frame]
        self.foot_weights = np.where(target['contact'][frame], 350.0, 110.0)
        self.orientation_weights = np.where(target['contact'][frame], 12.0, 5.0)
        self.root_weights = layout.root_weights
        self.ids = layout.ids
        self.torso = layout.torso
        self._landmark_ids = layout.landmark_ids
        self._landmark_targets = np.concatenate([self.target_knees, self.target_elbows, self.target_wrists])
        self._landmark_weights = layout.landmark_weights
        self._landmark_jacobian_blocks = layout.landmark_jacobian_blocks
        self._target_foot_rot_t = self.target_foot_rot.transpose(0, 2, 1)
        self._target_torso_rot_t = self.target_torso_rot.T
        self._relative_rotations = None

        low = dst.limits[self.active, 0] + cfg.joint_margin
        high = dst.limits[self.active, 1] - cfg.joint_margin
        bounds = np.array([
            cfg.root_xy_allowance, cfg.root_xy_allowance, cfg.root_z_allowance
        ])
        self.lower = np.concatenate((self.desired_root - bounds, low))
        self.upper = np.concatenate((self.desired_root + bounds, high))
        self.has_history = bool(history)
        if self.has_history:
            self.previous = history[-1][self.active_qpos].copy()
            max_delta = retargeter.speed_limits[self.active] * cfg.velocity_fraction * dt
            self.lower[3:] = np.maximum(self.lower[3:], self.previous - max_delta)
            self.upper[3:] = np.minimum(self.upper[3:], self.previous + max_delta)
            self.initial = np.concatenate((history[-1][:3], self.previous))
            self.expected = (
                self.previous
                if len(history) < 2
                else 2.0 * self.previous - history[-2][self.active_qpos]
            )
        else:
            self.previous = retargeter.nominal[self.active].copy()
            self.expected = self.previous.copy()
            self.initial = np.concatenate((self.desired_root, self.previous))
        self.initial = np.clip(self.initial, self.lower + 1e-9, self.upper - 1e-9)
        self._last_x = None
        self._com_prepared = False
        self._nominal = retargeter.nominal[self.active].copy()
        # These rows are constant throughout one bounded solve. Return a copy
        # per evaluation: scipy may retain/modify a previously returned array.
        # Task rows: feet position/orientation (12), clearance (2), root (3),
        # torso (3), knees/elbows/wrists (18), then joint regularization.
        regularizers = (0.05, 0.15, 0.20) if self.has_history else (0.05,)
        self._regularization_targets = np.stack(
            (self._nominal, self.previous, self.expected) if self.has_history else (self._nominal,)
        )
        self._regularization_weights = np.asarray(regularizers)[:, None]
        # Native IK constructs its own Jacobian. Allocate the Python matrix
        # only when a Python solve/evaluation or the existing TRF fallback
        # requests it; native frames normally never use this matrix.
        self._constant_jacobian_cache = None
        self._position_jacobian = self._rotation_jacobian = None

    @property
    def _constant_jacobian(self):
        if self._constant_jacobian_cache is None:
            result = np.zeros((38 + self._regularization_targets.size, self.variables))
            result[14:17, :3] = np.diag(self.root_weights)
            for block, weight in enumerate(self._regularization_weights[:, 0]):
                rows = 38 + block * len(self.active) + np.arange(len(self.active))
                result[rows, 3 + np.arange(len(self.active))] = weight
            self._constant_jacobian_cache = result
        return self._constant_jacobian_cache

    def _set(self, x, prepare_jacobian=False):
        x = np.asarray(x)
        if self._last_x is None or not np.array_equal(x, self._last_x):
            self.base[:3] = x[:3]
            self.base[self.active_qpos] = x[3:]
            self.dst.set(self.base)
            self._last_x = x.copy()
            self._com_prepared = False
            # least_squares normally asks for residual then Jacobian at the
            # same x. Share FK-derived geometry and rotation logs between them.
            self._feet, self._foot_rot, self._foot_height = self.dst.foot_pose()
            torso_rotation = self.dst.data.xmat[self.torso].reshape(3, 3)
            if self._relative_rotations is None:
                self._relative_rotations = np.empty((3, 3, 3))
            np.matmul(self._foot_rot, self._target_foot_rot_t, out=self._relative_rotations[:2])
            np.matmul(torso_rotation, self._target_torso_rot_t, out=self._relative_rotations[2])
            self._orientation_errors = Rotation.from_matrix(self._relative_rotations).as_rotvec()
        if prepare_jacobian and not self._com_prepared:
            # mj_jac uses subtree COM data in addition to mj_kinematics output.
            mujoco.mj_comPos(self.dst.model, self.dst.data)
            self._com_prepared = True

    def residual(self, x):
        self._set(x)
        # The solver owns every returned residual. Fill its existing task order
        # directly rather than allocating and concatenating many small blocks.
        result = np.empty(len(self._constant_jacobian))
        feet = result[:6].reshape(2, 3)
        np.subtract(self._feet, self.target_feet, out=feet)
        feet *= self.foot_weights[:, None]
        np.multiply(self._orientation_errors[:2], self.orientation_weights[:, None],
                    out=result[6:12].reshape(2, 3))
        clearance = result[12:14]
        np.subtract(self._foot_height, self.cfg.clearance, out=clearance)
        np.minimum(clearance, 0.0, out=clearance)
        clearance *= 700.0
        np.subtract(x[:3], self.desired_root, out=result[14:17])
        result[14:17] *= self.root_weights
        np.multiply(self._orientation_errors[2], 8.0, out=result[17:20])
        landmarks = result[20:38].reshape(6, 3)
        np.subtract(self.dst.data.xpos[self._landmark_ids], self._landmark_targets, out=landmarks)
        landmarks *= self._landmark_weights
        regularization = result[38:].reshape(self._regularization_targets.shape)
        np.subtract(x[3:], self._regularization_targets, out=regularization)
        regularization *= self._regularization_weights
        return result

    def _body_jacobian(self, body, point=None, *, need_position=True, need_rotation=True):
        if need_position and self._position_jacobian is None:
            self._position_jacobian = np.zeros((3, self.dst.model.nv))
        if need_rotation and self._rotation_jacobian is None:
            self._rotation_jacobian = np.zeros((3, self.dst.model.nv))
        position = self._position_jacobian if need_position else None
        rotation = self._rotation_jacobian if need_rotation else None
        if point is None:
            mujoco.mj_jacBody(
                self.dst.model, self.dst.data, position, rotation, body
            )
        else:
            mujoco.mj_jac(
                self.dst.model, self.dst.data, position, rotation, point, body
            )
        # Advanced indexing owns its memory; subsequent scratch writes cannot
        # alter a Jacobian retained by the caller.
        return (position[:, self.variable_dofs] if need_position else None,
                rotation[:, self.variable_dofs] if need_rotation else None)

    def jacobian(self, x):
        self._set(x, prepare_jacobian=True)
        dst, cfg = self.dst, self.cfg
        positions = dst.data.xpos
        result = self._constant_jacobian.copy()
        for side, body in enumerate(dst.feet):
            position_jacobian, rotation_jacobian = self._body_jacobian(
                body, self._feet[side]
            )
            result[3 * side:3 * side + 3] = position_jacobian * self.foot_weights[side]
            result[6 + 3 * side:9 + 3 * side] = (
                so3_left_jacobian_inverse(self._orientation_errors[side])
                @ rotation_jacobian
            ) * self.orientation_weights[side]

            if self._foot_height[side] < cfg.clearance:
                centers = dst.foot_samples[side] @ self._foot_rot[side].T + positions[body]
                heights = centers[:, 2] - dst.foot_radii[side]
                tied = np.flatnonzero(heights <= heights.min() + 1e-10)
                # Preserve the tied-min subgradient at the same mean point.
                # v(point) = v(sole) + omega x (point - sole); only its z row
                # is needed for clearance, so no additional native Jacobian.
                point = centers[tied].mean(axis=0)
                offset = point - self._feet[side]
                result[12 + side] = (
                    position_jacobian[2] + offset[1] * rotation_jacobian[0]
                    - offset[0] * rotation_jacobian[1]
                ) * 700.0

        _, torso_rotation_jacobian = self._body_jacobian(self.torso, need_position=False)
        result[17:20] = (
            so3_left_jacobian_inverse(self._orientation_errors[2]) @ torso_rotation_jacobian
        ) * 8.0
        for start, body, weight in self._landmark_jacobian_blocks:
            result[start:start + 3] = self._body_jacobian(body, need_rotation=False)[0] * weight
        return result


class Retargeter:
    def __init__(self, g1_xml=G1_XML, x2_xml=X2_XML, x2_urdf=X2_URDF, cfg=Settings()):
        if cfg.solver not in ('trf', 'bounded-gn', 'bounded-gn-native'):
            raise ValueError('solver must be trf, bounded-gn or bounded-gn-native')
        if cfg.solver.startswith('bounded-gn') and not cfg.analytic_jacobian:
            raise ValueError('bounded-gn variants require analytic_jacobian')
        if cfg.contact_model not in ('sole', 'rolling'):
            raise ValueError('contact_model must be sole or rolling')
        if not np.isfinite(cfg.contact_point_speed) or cfg.contact_point_speed <= 0:
            raise ValueError('contact_point_speed must be finite and positive')
        self.src, self.dst, self.cfg = Robot(g1_xml), Robot(x2_xml), cfg
        if self.src.joint_names != G1_JOINTS:
            raise ValueError("G1 MJCF qpos order does not match the official SONIC 29-DOF layout")
        self.speed_limits = velocity_limits(x2_urdf, self.dst.joint_names)
        configured = runpy.run_path(str(ROOT / 'x2_config/shared/policy_defs.py'))
        self.isaaclab_names = configured['ISAACLAB_JOINT_ORDER']
        self.action_names = configured['ACTION_JOINT_ORDER']
        self.mj_to_il = name_mapping(self.dst.joint_names, self.isaaclab_names)
        self.il_to_mj = name_mapping(self.isaaclab_names, self.dst.joint_names)
        if (len(self.action_names) != 29 or len(set(self.action_names)) != 29
                or set(self.action_names) != set(self.dst.joint_names) - {'head_yaw_joint', 'head_pitch_joint'}):
            raise ValueError('Configured X2 action order must contain the 29 non-head joints')
        self.action_indices = np.array([self.dst.joint_names.index(n) for n in self.action_names])
        self.active = np.array([i for i, n in enumerate(self.dst.joint_names) if not ('head_' in n or 'wrist_' in n)])
        self.fixed = np.array([i for i in range(len(self.dst.joint_names)) if i not in self.active])
        self.nominal = np.zeros(len(self.dst.joint_names))
        for i, n in enumerate(self.dst.joint_names):
            if 'hip_pitch' in n: self.nominal[i] = -0.15
            elif '_knee' in n: self.nominal[i] = 0.35
            elif 'ankle_pitch' in n: self.nominal[i] = -0.20
            elif 'elbow' in n: self.nominal[i] = -1.0
            elif 'shoulder_roll' in n: self.nominal[i] = 0.2 if n.startswith('left') else -0.2
        def length(robot, side, a, b):
            return np.linalg.norm(robot.neutral_pos[robot.body(side + a)] - robot.neutral_pos[robot.body(side + b)])
        self.leg_scale = float(np.mean([
            sum(length(self.dst, s, a, b) for a, b in [('_hip_roll_link', '_knee_link'), ('_knee_link', '_ankle_roll_link')]) /
            sum(length(self.src, s, a, b) for a, b in [('_hip_roll_link', '_knee_link'), ('_knee_link', '_ankle_roll_link')]) for s in SIDES]))
        self.arm_scales = []
        # Use matching distal wrist points; the two wrist chains have different orders.
        self.source_wrists = ['left_wrist_yaw_link', 'right_wrist_yaw_link']
        self.target_wrists = ['left_wrist_roll_link', 'right_wrist_roll_link']
        for side, sw, tw in zip(SIDES, self.source_wrists, self.target_wrists):
            a = length(self.dst, side, '_shoulder_pitch_link', '_elbow_link') / length(self.src, side, '_shoulder_pitch_link', '_elbow_link')
            b = np.linalg.norm(self.dst.neutral_pos[self.dst.body(tw)] - self.dst.neutral_pos[self.dst.body(side + '_elbow_link')]) / np.linalg.norm(self.src.neutral_pos[self.src.body(sw)] - self.src.neutral_pos[self.src.body(side + '_elbow_link')])
            self.arm_scales.append((float(a), float(b)))

        self._native_solver = None
        if cfg.solver == 'bounded-gn-native':
            from x2_retarget_native import NativeRetargeter
            # Loading only: native builds are explicit offline operations.
            self._native_solver = NativeRetargeter(self.dst.path, library_dir=cfg.native_library_dir)

    @property
    def reference_preview_solver(self):
        """Reuse the explicitly loaded native library for reference fitting."""
        return None if self._native_solver is None else self._native_solver.preview_fit

    @property
    def reference_projection_solver(self):
        """Reuse the same native library for final reference feasibility."""
        return None if self._native_solver is None else self._native_solver.project

    def close(self):
        if self._native_solver is not None:
            self._native_solver.close()

    def targets(self, q, dt):
        s, d, cfg = self.src, self.dst, self.cfg
        fk = s.sample(q)
        root_r = quat_matrix(q[:, 3:7])
        root = q[:, :3].copy()
        root[:, 2] = d.standing_height + self.leg_scale * (root[:, 2] - s.standing_height)
        feet = np.empty_like(fk['feet']); foot_r = fk['feet_rot'].copy()
        for side in range(2):
            relative = np.einsum('tji,tj->ti', root_r, fk['feet'][:, side] - q[:, :3])
            mapped = d.neutral_feet[side] + self.leg_scale * (relative - s.neutral_feet[side])
            feet[:, side] = root + np.einsum('tij,tj->ti', root_r, mapped)
            for t in range(len(q)):
                feet[t, side, 2] = cfg.clearance + self.leg_scale * max(0, fk['clearance'][t, side]) + d.sole_height_for_rotation(side, foot_r[t, side])
        foot_speed = np.linalg.norm(np.gradient(fk['feet'], dt, axis=0)[:, :, :2], axis=2)
        angular_speed = np.zeros((len(q), 2))
        for side in range(2):
            delta = Rotation.from_matrix(fk['feet_rot'][:-1, side]).inv() * Rotation.from_matrix(fk['feet_rot'][1:, side])
            rates = np.linalg.norm(delta.as_rotvec(), axis=1) / dt
            angular_speed[:, side] = np.r_[rates[0], rates]
        contact = estimate_contacts(fk['clearance'], foot_speed, angular_speed, dt, cfg)
        point_speed = None
        if cfg.contact_model == 'rolling':
            point_speed = support_point_speeds(s, q, dt)
            contact = estimate_contacts(fk['clearance'], point_speed, np.zeros_like(point_speed),
                                        dt, replace(cfg, contact_speed=cfg.contact_point_speed))
        # Only low-velocity support candidates are anchored. Preserve rolling
        # orientation instead of treating every angular motion as a swing.
        raw_feet = feet.copy()
        support_offsets = np.zeros_like(feet)
        for side in range(2):
            shifts = np.zeros((len(q), 3))
            known = np.zeros(len(q), dtype=bool)
            for a, b in segments(contact[:, side]):
                if cfg.contact_model == 'rolling':
                    offsets = d.foot_samples[side] - d.soles[side]
                    rotated = np.einsum('tij,pj->tpi', foot_r[a:b, side], offsets)
                    heights = rotated[:, :, 2] - d.foot_radii[side]
                    pivot = int(np.argmin(heights.mean(0)))
                    points = raw_feet[a:b, side] + rotated[:, pivot]
                    anchor_xy = np.median(points[:, :2], axis=0)
                    feet[a:b, side, :2] = anchor_xy - rotated[:, pivot, :2]
                    support_offsets[a:b, side] = offsets[pivot]
                    # Keep original rotations and the per-frame geometric
                    # clearance. The fixed pivot is a kinematic approximation,
                    # not a full rolling-contact dynamics constraint.
                else:
                    anchor = np.median(raw_feet[a:b, side], axis=0)
                    rot = Rotation.from_matrix(foot_r[a:b, side]).mean().as_matrix()
                    anchor[2] = cfg.clearance + d.sole_height_for_rotation(side, rot)
                    feet[a:b, side] = anchor
                    foot_r[a:b, side] = rot
                shifts[a:b] = feet[a:b, side] - raw_feet[a:b, side]
                known[a:b] = True
            # Ease foot positions through swing to avoid discontinuities at the
            # contact anchors. Endpoints outside known runs keep their raw target.
            ids = np.flatnonzero(known)
            if len(ids):
                for k in range(3):
                    shifts[~known, k] = np.interp(np.flatnonzero(~known), ids, shifts[ids, k], left=0, right=0)
                feet[~known, side] = raw_feet[~known, side] + shifts[~known]
                for t in np.flatnonzero(~known):
                    feet[t, side, 2] = max(feet[t, side, 2], cfg.clearance + d.sole_height_for_rotation(side, foot_r[t, side]))
        torso_r = fk['body_rot'][:, s.body('torso_link')]
        # Root-local leg displacement, separate upper/lower arm bone scaling.
        knee, elbow, wrist = [], [], []
        for side, sw, tw, scales in zip(SIDES, self.source_wrists, self.target_wrists, self.arm_scales):
            knee_id = s.body(side + '_knee_link'); dst_knee = d.body(side + '_knee_link')
            rel = np.einsum('tji,tj->ti', root_r, fk['body_pos'][:, knee_id] - q[:, :3])
            mapped = d.neutral_pos[dst_knee] + self.leg_scale * (rel - s.neutral_pos[knee_id])
            knee.append(root + np.einsum('tij,tj->ti', root_r, mapped))
            # Locate the target shoulder via target torso's calibrated geometry.
            ds = d.body(side + '_shoulder_pitch_link'); dt = d.body('torso_link')
            shoulder_local = d.neutral_rot[dt].T @ (d.neutral_pos[ds] - d.neutral_pos[dt])
            torso_offset = d.neutral_pos[dt]
            shoulder = root + np.einsum('tij,j->ti', root_r, torso_offset) + np.einsum('tij,j->ti', torso_r, shoulder_local)
            sp = fk['body_pos'][:, s.body(side + '_shoulder_pitch_link')]
            ep = fk['body_pos'][:, s.body(side + '_elbow_link')]
            wp = fk['body_pos'][:, s.body(sw)]
            et = shoulder + scales[0] * (ep - sp)
            elbow.append(et); wrist.append(et + scales[1] * (wp - ep))
        return dict(root=root, root_rot=root_r, feet=feet, feet_rot=foot_r, contact=contact,
                    support_offsets=support_offsets, source_support_point_speed=point_speed,
                    knees=np.stack(knee, 1), elbows=np.stack(elbow, 1), wrists=np.stack(wrist, 1),
                    torso_rot=torso_r, source_fk=fk, source_foot_speed=foot_speed, source_foot_angular_speed=angular_speed)

    def solve(self, q, dt):
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError('dt must be finite and positive')
        q = validate_trajectory(q, self.src.model.nq)
        cfg, dst = self.cfg, self.dst
        target = self.targets(q, dt)
        if 'root_quaternion' in target:
            root_quaternion = np.asarray(target['root_quaternion'], dtype=np.float64)
            if (root_quaternion.shape != (len(q), 4)
                    or not np.isfinite(root_quaternion).all()
                    or np.any(np.abs(np.linalg.norm(root_quaternion, axis=1) - 1.) > 1e-6)):
                raise ValueError('Root orientation targets must be finite unit wxyz quaternions')
            target['root_quaternion'] = root_quaternion
        result, solves = [], []
        layout = _FrameLayout(self)
        active_adr, ids = layout.active_qpos, layout.ids
        for frame in range(len(q)):
            problem = _FrameProblem(self, q[frame], target, frame, dt, result, layout=layout)
            jacobian = problem.jacobian if cfg.analytic_jacobian else '2-point'
            if self._native_solver is not None:
                opt = self._native_solver.solve(problem, max_nfev=cfg.max_nfev,
                                                ftol=2e-5, xtol=2e-5, gtol=1e-5)
            else:
                solver = _bounded_gauss_newton if cfg.solver == 'bounded-gn' else least_squares
                opt = solver(
                    problem.residual,
                    problem.initial,
                    jac=jacobian,
                    bounds=(problem.lower, problem.upper),
                    max_nfev=cfg.max_nfev,
                    ftol=2e-5,
                    xtol=2e-5,
                    gtol=1e-5,
                )
            final = problem.base.copy()
            final[:3] = opt.x[:3]
            final[active_adr] = opt.x[3:]
            result.append(final)
            solves.append(dict(
                success=bool(opt.success), nfev=int(opt.nfev),
                njev=int(opt.njev) if opt.njev is not None else None,
                cost=float(opt.cost),
            ))
            if cfg.solver.startswith('bounded-gn'):
                solves[-1].update({key: opt[key] for key in (
                    'termination', 'qp_iterations', 'rejected_trials', 'fallback_reason')})
        result = np.array(result)
        actual = dst.sample(result)
        report = self.report(q, result, target, actual, solves, dt)
        if self._native_solver is not None:
            report['native_backend'] = self._native_solver.metadata
        qvel = np.zeros((len(result), dst.model.nv))
        for i in range(len(result) - 1):
            mujoco.mj_differentiatePos(dst.model, qvel[i], dt, result[i], result[i + 1])
        qvel[-1] = qvel[-2]
        arrays = dict(qpos=result, qvel=qvel, source_qpos=q, fps=np.array(1 / dt),
                      timestamps=np.arange(len(q)) * dt, joint_names=np.array(dst.joint_names),
                      body_names=np.array(dst.body_names), contact=target['contact'],
                      left_contact=target['contact'][:, 0], right_contact=target['contact'][:, 1],
                      target_feet=target['feet'], actual_feet=actual['feet'],
                      target_root=target['root'], actual_foot_clearance=actual['clearance'],
                      source_foot_clearance=target['source_fk']['clearance'],
                      source_foot_speed=target['source_foot_speed'],
                      source_foot_angular_speed=target['source_foot_angular_speed'],
                      target_wrists=target['wrists'], actual_wrists=actual['body_pos'][:, ids['wrists']],
                      root_position=result[:, :3], root_quaternion=result[:, 3:7],
                      source_joint_names=np.array(self.src.joint_names),
                      dof_pos_isaaclab_configured_order=result[:, 7:][:, self.mj_to_il],
                      dof_pos_action_order=result[:, 7:][:, self.action_indices],
                      isaaclab_joint_names=np.array(self.isaaclab_names),
                      action_joint_names=np.array(self.action_names),
                      schema_version=np.array('x2-retarget-v1'), quaternion_order=np.array('wxyz'))
        if target['source_support_point_speed'] is not None:
            arrays.update(source_support_point_speed=target['source_support_point_speed'],
                          support_offsets=target['support_offsets'])
        return arrays, report

    def report(self, source, q, target, actual, solves, dt):
        cfg = self.cfg
        error = np.linalg.norm(actual['feet'] - target['feet'], axis=2)
        delta = np.diff(q[:, self.dst.qadr], axis=0) / dt
        acceleration = np.diff(delta, axis=0) / dt
        limit_violation = np.maximum(self.dst.limits[:, 0] - q[:, 7:], q[:, 7:] - self.dst.limits[:, 1]).clip(0)
        slip, contacts = [], []
        support_points = actual['feet'] + np.einsum(
            'tsij,tsj->tsi', actual['feet_rot'], target['support_offsets'])
        for side in range(2):
            for a, b in segments(target['contact'][:, side]):
                points = support_points[a:b, side, :2]
                max_slip = float(np.linalg.norm(points[:, None] - points[None, :], axis=2).max())
                slip.append(max_slip)
                contacts.append(dict(foot=SIDES[side], start_frame=int(a), end_frame_exclusive=int(b), slip_m=max_slip))
        grounded = target['source_fk']['clearance'] < cfg.contact_height
        if cfg.contact_model == 'rolling':
            fast_grounded = grounded & (target['source_support_point_speed'] > cfg.contact_point_speed)
        else:
            fast_grounded = grounded & ((target['source_foot_speed'] > cfg.contact_speed) | (target['source_foot_angular_speed'] > cfg.contact_angular_speed))
        collision_pairs, collision_frames = {}, 0
        for t, frame in enumerate(q):
            self.dst.data.qpos[:] = frame
            # Collision screening reads geometry only. The position stage
            # computes the same contacts without velocity/actuation/acceleration.
            mujoco.mj_fwdPosition(self.dst.model, self.dst.data)
            frame_collides = False
            for c in self.dst.data.contact:
                if c.dist >= -1e-4:
                    continue
                bodies = [self.dst.model.geom_bodyid[g] for g in c.geom]
                if bodies[0] == bodies[1] or 0 in bodies:
                    continue
                pair = ' / '.join(sorted(self.dst.model.body(b).name for b in bodies))
                depth = -float(c.dist)
                if pair not in collision_pairs or collision_pairs[pair]['max_depth_m'] < depth:
                    collision_pairs[pair] = dict(max_depth_m=depth, frame=t)
                frame_collides |= depth > cfg.self_collision_limit
            collision_frames += int(frame_collides)
        wrist_ids = [self.dst.body(n) for n in self.target_wrists]
        wrist_error = np.linalg.norm(actual['body_pos'][:, wrist_ids] - target['wrists'], axis=2)
        flags = []
        if error.max() > cfg.foot_error_limit: flags.append('foot_target_error')
        if -actual['clearance'].min() > cfg.penetration_limit: flags.append('foot_ground_penetration')
        if max(slip, default=0) > cfg.slip_limit: flags.append('support_foot_slip')
        if limit_violation.max() > 1e-7: flags.append('joint_limit_violation')
        if np.max(np.abs(delta) / self.speed_limits) > cfg.velocity_fraction + 1e-6: flags.append('joint_speed_limit_violation')
        if any(not s['success'] for s in solves): flags.append('ik_iteration_limit')
        if collision_frames: flags.append('self_collision_penetration')
        if wrist_error.max() > .05: flags.append('wrist_target_error')
        source_flags = []
        if float(fast_grounded.mean()) > .15: source_flags.append('source_grounded_motion_ambiguous')
        if not np.any(target['contact']): source_flags.append('no_confident_support_contact')
        yaw = lambda z: np.unwrap(Rotation.from_quat(z[:, [4, 5, 6, 3]]).as_euler('xyz')[:, 2])
        return dict(
            stage='offline_kinematic_retargeting', frames=len(q), fps=1 / dt, duration_s=(len(q)-1)*dt,
            ik_jacobian='mujoco_analytic' if cfg.analytic_jacobian else 'scipy_2_point',
            ik_solver=cfg.solver,
            finite=bool(np.isfinite(q).all()), ik_converged_frames=sum(s['success'] for s in solves),
            kinematic_checks_passed=not flags, kinematic_failures=flags,
            source_quality_warnings=source_flags,
            training_ready=False, dynamic_tracking_tested=False,
            training_note='Kinematic prototype. Requires source contact review, longer clips, and physics-based tracking validation.',
            contact_method=('Ground-point velocity and retained foot rotation; kinematic fixed-pivot approximation'
                            if cfg.contact_model == 'rolling' else 'Sole-center velocity and angular-speed heuristic'),
            contact_model=cfg.contact_model,
            contact_note='Estimated reference contacts with minimum duration; not measured contact forces',
            support_slip_point='fixed support pivot' if cfg.contact_model == 'rolling' else 'sole center',
            support_contact_fraction=target['contact'].mean(0).tolist(),
            source_grounded_fast_fraction=float(fast_grounded.mean()),
            source_entire_foot_clearance_frames_above_2cm=(target['source_fk']['clearance'] > .02).sum(0).tolist(),
            source_sole_center_frames_above_2cm=(target['source_fk']['feet'][:, :, 2] > .02).sum(0).tolist(),
            source_foot_min_height_m=float(target['source_fk']['clearance'].min()),
            root_displacement_m=(q[-1, :3]-q[0, :3]).tolist(),
            source_root_displacement_m=(source[-1, :3]-source[0, :3]).tolist(),
            root_yaw_change_rad=float(yaw(q)[-1]-yaw(q)[0]),
            source_root_yaw_change_rad=float(yaw(source)[-1]-yaw(source)[0]),
            root_target_position_error_max_m=float(np.linalg.norm(q[:, :3] - target['root'], axis=1).max()),
            foot_error_rms_m=float(np.sqrt(np.mean(error**2))), foot_error_max_m=float(error.max()),
            wrist_error_rms_m=float(np.sqrt(np.mean(wrist_error**2))), wrist_error_max_m=float(wrist_error.max()),
            minimum_foot_collision_height_m=float(actual['clearance'].min()),
            support_slip_max_m=max(slip, default=None), support_segments=contacts,
            joint_limit_violation_max_rad=float(limit_violation.max()),
            joint_speed_max_rad_s=float(np.abs(delta).max()),
            joint_speed_limit_ratio_max=float(np.max(np.abs(delta)/self.speed_limits)),
            joint_acceleration_max_rad_s2=float(np.abs(acceleration).max()) if acceleration.size else 0,
            acceleration_limits_enforced=False,
            self_collision_pairs=collision_pairs, self_collision_frames_above_limit=collision_frames,
            self_collision_check='MuJoCo enabled collision pairs only; post-solve screening, not collision-constrained IK',
            quaternion_norm_max_error=float(np.max(np.abs(np.linalg.norm(q[:, 3:7], axis=1)-1))),
            locked_joint_names=[self.dst.joint_names[i] for i in self.fixed],
            source_xml=str(self.src.path), target_xml=str(self.dst.path),
            joint_mapping=dict(mujoco_joint_names=self.dst.joint_names,
                               isaaclab_joint_names_from_project_config=self.isaaclab_names,
                               mujoco_to_isaaclab_dof=self.mj_to_il.tolist(),
                               isaaclab_to_mujoco_dof=self.il_to_mj.tolist(),
                               mujoco_to_action_dof=self.action_indices.tolist(),
                               verification='Unique names and roundtrip verified against project config; live IsaacLab body/DOF traversal not verified'),
            calibration=dict(leg_scale=self.leg_scale, arm_scales=self.arm_scales,
                             source_neutral_root_height_m=self.src.standing_height,
                             target_neutral_root_height_m=self.dst.standing_height,
                             source_sole_offsets=self.src.soles.tolist(), target_sole_offsets=self.dst.soles.tolist()),
            settings=asdict(cfg), solver_frame_results=solves)
