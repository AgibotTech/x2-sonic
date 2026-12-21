"""Constraints on sampled X2 references, independent of tracker actions/PD.

Velocity is the backward difference of consecutive poses, acceleration the
difference of those velocities. Limits apply at the caller's fixed timestep;
they do not constrain continuous-time acceleration, torque, or contact forces.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path
from typing import Protocol

import numpy as np
import yaml
from scipy.linalg import cholesky_banded, cho_solve_banded

from sonic_x2_policy import validate_qpos


class ReferencePostprocessor(Protocol):
    """Extension point after retargeting, blending and 50 Hz resampling.

    Keep the first pose and root trajectory unchanged. ``initial_velocity`` is
    the incoming 31-joint velocity of the committed previous plan, in MJ order.
    Return the same qpos shape plus JSON-serializable diagnostics; do not retain
    mutable preview state (processing an entire future horizon is speculative).
    """

    def process(self, qpos: np.ndarray, dt: float,
                initial_velocity: np.ndarray) -> tuple[np.ndarray, dict]: ...


@dataclass(frozen=True)
class JointLimits:
    names: tuple[str, ...]
    lower: np.ndarray
    upper: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    reference_offset: np.ndarray = field(default_factory=lambda: np.zeros(31))

    def __post_init__(self):
        if len(self.names) != 31 or len(set(self.names)) != 31:
            raise ValueError("expected 31 unique X2 joint names in MJ order")
        for field in ("lower", "upper", "velocity", "acceleration", "reference_offset"):
            value = np.array(getattr(self, field), dtype=np.float64, copy=True)
            if value.shape != (31,) or not np.isfinite(value).all():
                raise ValueError(f"{field} must contain 31 finite values")
            value.flags.writeable = False
            object.__setattr__(self, field, value)
        if np.any(self.lower >= self.upper):
            raise ValueError("joint lower limits must be below upper limits")
        if np.any(self.velocity <= 0) or np.any(self.acceleration <= 0):
            raise ValueError("velocity and acceleration limits must be positive")

    def as_dict(self):
        return {"joint_names": list(self.names), "lower_rad": self.lower.tolist(),
                "upper_rad": self.upper.tolist(), "velocity_rad_s": self.velocity.tolist(),
                "acceleration_rad_s2": self.acceleration.tolist(),
                "reference_offset_rad": self.reference_offset.tolist()}


def load_joint_limits(path: Path, names, position_bounds, urdf_velocity) -> JointLimits:
    """Read planner_reference_limits from joint_gains.yaml, never infer from PD."""
    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(raw, dict) or not isinstance(raw.get("planner_reference_limits"), dict):
        raise ValueError("config must contain planner_reference_limits")
    cfg = raw["planner_reference_limits"]
    allowed = {"velocity_fraction", "acceleration_rad_s2", "joint_margin_rad", "overrides"}
    if set(cfg) - allowed:
        raise ValueError(f"unknown planner_reference_limits fields: {set(cfg) - allowed}")
    if "rl_gains" in raw and set(raw["rl_gains"]) != set(names):
        raise ValueError("joint_gains.yaml joint names differ from X2 reference joints")
    fraction = float(cfg.get("velocity_fraction", 0.9))
    margin = float(cfg.get("joint_margin_rad", 0.003))
    acceleration = float(cfg["acceleration_rad_s2"])
    if not np.isfinite([fraction, margin, acceleration]).all():
        raise ValueError("reference limits must be finite")
    if not 0 < fraction <= 1 or margin < 0 or acceleration <= 0:
        raise ValueError("invalid reference velocity fraction, margin or acceleration")
    positions = np.asarray(position_bounds, dtype=np.float64)
    speeds = np.asarray(urdf_velocity, dtype=np.float64)
    if positions.shape != (31, 2) or speeds.shape != (31,):
        raise ValueError("expected 31 position ranges and URDF velocities")
    velocities = speeds * fraction
    accelerations = np.full(31, acceleration)
    offsets = np.zeros(31)
    overrides = cfg.get("overrides", {})
    if not isinstance(overrides, dict) or set(overrides) - set(names):
        raise ValueError("reference limit overrides must use known X2 joint names")
    for name, values in overrides.items():
        if not isinstance(values, dict) or set(values) - {"velocity_rad_s", "acceleration_rad_s2", "reference_offset_rad"}:
            raise ValueError(f"invalid reference limit fields for {name}")
        index = list(names).index(name)
        velocities[index] = float(values.get("velocity_rad_s", velocities[index]))
        accelerations[index] = float(values.get("acceleration_rad_s2", accelerations[index]))
        if 'reference_offset_rad' in values:
            if name not in ('left_ankle_roll_joint', 'right_ankle_roll_joint'):
                raise ValueError('reference_offset_rad is supported only for ankle roll joints')
            offsets[index] = float(values['reference_offset_rad'])
    if np.any(velocities > speeds):
        raise ValueError("reference velocity overrides must not exceed URDF limits")
    return JointLimits(tuple(names), positions[:, 0] + margin, positions[:, 1] - margin,
                       velocities, accelerations, offsets)


def _braking_speed(distance, acceleration, dt):
    """Exact discrete stopping-distance bound, including the upcoming step.

    At speed v, subsequent steps brake by a*dt until stopped. The travelled
    distance is dt*sum(max(v-k*a*dt, 0)). Invert its piecewise linear form so
    the limiter never reaches a position bound too fast to decelerate there.
    """
    distance = np.maximum(distance, 0.0)
    dv = acceleration * dt
    n = np.floor((np.sqrt(1.0 + 8.0 * distance / (dv * dt)) - 1.0) / 2.0)
    return n * dv + (distance - dt * dv * n * (n + 1) / 2) / ((n + 1) * dt)


def _differences(position):
    velocity = position.copy()
    velocity[1:] -= position[:-1]
    acceleration = velocity.copy()
    acceleration[1:] -= velocity[:-1]
    return np.concatenate([position, velocity, acceleration])


def _difference_transpose(values):
    position, velocity, acceleration = np.split(values, 3)
    velocity = velocity + acceleration
    velocity[:-1] -= acceleration[1:]
    position = position + velocity
    position[:-1] -= velocity[1:]
    return position


@lru_cache(maxsize=8)
def _preview_factor(frames, rho):
    # I + rho*A.T*A is pentadiagonal. Factor once per horizon length and
    # solve all 31 joints together; no additional QP package is needed.
    bands = np.zeros((3, frames))
    bands[0] = 1 + 9 * rho
    bands[0, -1] = 1 + 3 * rho
    bands[1, :-1] = -5 * rho
    bands[2, :-2] = rho
    if frames > 1:
        bands[0, -2] = 1 + 8 * rho
        bands[1, -2] = -3 * rho
    return cholesky_banded(bands, lower=True)


class JointLimitPostprocessor:
    """Preview trajectory fitting followed by exact feasible braking projection.

    Per-frame clipping chases an unreachable pose after every gait reversal,
    building phase lag and overshoot. A bounded ADMM least-squares fit uses the
    available horizon to begin braking before reversals, retaining gait phase.
    The final causal pass enforces every bound even if the fit hits its budget.
    """

    def __init__(self, limits: JointLimits, *, preview_solver=None, projection_solver=None):
        self.limits = limits
        # Optional preloaded native implementation of the same ADMM loop.
        # Bounds and the cached factor stay here. The optional final projection
        # implements the exact same causal pass in the already-loaded library.
        self.preview_solver = preview_solver
        self.projection_solver = projection_solver

    def _preview(self, desired, dt, incoming):
        reference = desired[1:, 7:]
        frames = len(reference)
        limits, rho = self.limits, 10.0
        lower = np.concatenate([
            np.broadcast_to(limits.lower, reference.shape),
            np.broadcast_to(-limits.velocity * dt, reference.shape),
            np.broadcast_to(-limits.acceleration * dt**2, reference.shape),
        ]).copy()
        upper = np.concatenate([
            np.broadcast_to(limits.upper, reference.shape),
            np.broadcast_to(limits.velocity * dt, reference.shape),
            np.broadcast_to(limits.acceleration * dt**2, reference.shape),
        ]).copy()
        for bound in (lower, upper):
            bound[frames] += desired[0, 7:]
            bound[2 * frames] += desired[0, 7:] + dt * incoming
            if frames > 1:
                bound[2 * frames + 1] -= desired[0, 7:]
        differences = _differences(reference)
        if np.all(differences >= lower - 1e-12) and np.all(differences <= upper + 1e-12):
            return desired, 0, 0.0
        factor = _preview_factor(frames, rho)
        if self.preview_solver is not None:
            # The objective, difference operator and bounds are independent
            # across joints. A feasible desired column is already its exact
            # minimizer; do not run all 500 ADMM iterations on that column
            # merely because another joint violates a bound. Keep the full
            # time horizon and the original solver/termination for the rest.
            constrained = np.any((differences < lower) | (differences > upper), axis=0)
            if np.all(constrained):
                position, iterations, residual = self.preview_solver(reference, lower, upper, factor, rho)
            else:
                fitted, iterations, residual = self.preview_solver(
                    reference[:, constrained], lower[:, constrained], upper[:, constrained], factor, rho)
                position = reference.copy()
                position[:, constrained] = fitted
            result = desired.copy()
            result[1:, 7:] = position
            return result, iterations, residual
        projected = np.clip(differences, lower, upper)
        dual = np.zeros_like(projected)
        for iteration in range(500):
            position = cho_solve_banded(
                (factor, True), reference + rho * _difference_transpose(projected - dual),
                check_finite=False)
            differences = _differences(position)
            previous = projected
            projected = np.clip(differences + dual, lower, upper)
            dual += differences - projected
            residual = float(np.max(np.abs(differences - projected)))
            if residual < 1e-6 and np.max(np.abs(projected - previous)) < 1e-6:
                break
        result = desired.copy()
        result[1:, 7:] = position
        return result, iteration + 1, residual

    def process(self, qpos, dt, initial_velocity):
        desired = validate_qpos(qpos)
        if desired.ndim != 2 or len(desired) < 2:
            raise ValueError("expected at least two X2 reference poses")
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError("reference timestep must be finite and positive")
        velocity = np.array(initial_velocity, dtype=np.float64, copy=True)
        limits = self.limits
        if velocity.shape != (31,) or not np.isfinite(velocity).all():
            raise ValueError("incoming joint velocity must contain 31 finite values")
        if np.any(np.abs(velocity) > limits.velocity + 1e-8):
            raise ValueError("incoming reference velocity exceeds joint limits")
        position = desired[0, 7:].copy()
        if np.any(position < limits.lower - 1e-8) or np.any(position > limits.upper + 1e-8):
            raise ValueError("initial reference pose exceeds joint limits; cannot preserve continuity")
        fitted, iterations, residual = self._preview(desired, dt, velocity)
        result = self._project(fitted, dt, velocity)
        report = self._report(desired, result, dt, initial_velocity)
        report.update(
            method="preview_fit_with_feasible_projection",
            preview_backend="native" if self.preview_solver is not None else "python",
            projection_backend="native" if self.projection_solver is not None else "python",
            preview_iterations=iterations, preview_residual_rad=residual,
            feasibility_correction_max_rad=float(np.max(np.abs(result[:, 7:] - fitted[:, 7:]))),
        )
        return result, report

    def _project(self, fitted, dt, initial_velocity):
        """Enforce joint bounds after a speculative fit; preserve its first pose."""
        limits = self.limits
        if self.projection_solver is not None:
            return self.projection_solver(fitted, dt, initial_velocity, limits.lower, limits.upper,
                                          limits.velocity, limits.acceleration)
        position = fitted[0, 7:].copy()
        velocity = np.array(initial_velocity, dtype=np.float64, copy=True)
        result = fitted.copy()
        dv = limits.acceleration * dt
        for frame in range(1, len(result)):
            low = np.maximum.reduce([
                -limits.velocity, velocity - dv,
                -_braking_speed(position - limits.lower, limits.acceleration, dt),
            ])
            high = np.minimum.reduce([
                limits.velocity, velocity + dv,
                _braking_speed(limits.upper - position, limits.acceleration, dt),
            ])
            if np.any(low > high + 1e-8):
                raise ValueError("incoming reference cannot brake within position/acceleration limits")
            # Track fitted velocity with damped position feedback. Chasing the
            # next pose with gain 1/dt amplifies tiny ADMM residuals into large
            # oscillations when consecutive acceleration bounds are active.
            requested = ((fitted[frame, 7:] - fitted[frame - 1, 7:]) / dt
                         + (fitted[frame - 1, 7:] - position) * min(10.0, 1 / dt))
            velocity = np.clip(requested, low, np.maximum(low, high))
            position = position + velocity * dt
            result[frame, 7:] = position
        return result

    def _report(self, desired, result, dt, initial_velocity):
        limits = self.limits
        velocities = np.diff(result[:, 7:], axis=0) / dt
        accelerations = np.diff(np.vstack([initial_velocity, velocities]), axis=0) / dt
        error = np.abs(result[:, 7:] - desired[:, 7:])
        report = {
            "dt": float(dt), "frames": len(result),
            "position_limit_violation_max_rad": float(np.maximum(
                np.maximum(limits.lower - result[:, 7:], result[:, 7:] - limits.upper), 0).max()),
            "modified_joint_samples": int(np.count_nonzero(error > 1e-8)),
            "max_position_correction_rad": float(error.max()),
            "joint_speed_max_rad_s": float(np.abs(velocities).max()),
            "joint_acceleration_max_rad_s2": float(np.abs(accelerations).max()),
            "velocity_limit_ratio_max": float((np.abs(velocities) / limits.velocity).max()),
            "acceleration_limit_ratio_max": float((np.abs(accelerations) / limits.acceleration).max()),
        }
        return report
