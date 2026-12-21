"""Explicit zero-command reference plans, with a checked stationary terminal.

This module never holds policy actions or motor commands. It retains an entire
generated stopping trajectory, slows its final geometric path, then deliberately
extends one terminal reference pose. Contacts are reference-geometry evidence,
not measurements of the real robot's support forces.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


TAIL_SECONDS = .30
SETTLE_SECONDS = 1.0
# These decide whether a generated reference is a standing-plan candidate;
# they do not alter any measured-state, arming, or joint-limit protection.
FOOT_SPEED = .05
SOURCE_FOOT_SPEED = .10
ROOT_SPEED = .03
FOOT_ANGULAR_SPEED = .50
ROOT_ANGULAR_SPEED = .20
JOINT_SPEED = 1.2
HEADING_ERROR = math.radians(3.)


def eligible_signature(command, heading):
    """A true zero-speed intent; mode 0 alone also includes in-place turns."""
    command.intent()
    if not np.isfinite(heading):
        raise ValueError('idle reference heading must be finite')
    if any(float(getattr(command, key)) != 0. for key in ('vx', 'vy', 'yaw_rate')):
        return None
    return (float(command.height), math.atan2(math.sin(heading), math.cos(heading)),
            command.mode_override, int(command.motion_mode))


class _PoseSampler:
    """Generic G1/X2 sampler which preserves exact values at grid points."""
    def __init__(self, qpos, fps):
        self.qpos = np.array(qpos, dtype=np.float64, copy=True)
        self.fps = float(fps)
        if (self.qpos.ndim != 2 or self.qpos.shape[1] not in (36, 38)
                or len(self.qpos) < 2 or not np.isfinite(self.qpos).all()
                or not np.isfinite(self.fps) or self.fps <= 0):
            raise ValueError('invalid idle reference trajectory')
        if not np.allclose(np.linalg.norm(self.qpos[:, 3:7], axis=1), 1., atol=1e-3, rtol=0.):
            raise ValueError('idle reference quaternions must be unit WXYZ')
        self.end = (len(self.qpos)-1) / self.fps
        self.rotation = Slerp(np.arange(len(self.qpos))/self.fps,
                              Rotation.from_quat(self.qpos[:, [4, 5, 6, 3]]))
        self.qpos.flags.writeable = False

    def sample(self, times, *, extend=False):
        times = np.asarray(times, dtype=np.float64)
        if not np.isfinite(times).all() or np.any(times < -1e-8):
            raise ValueError('invalid idle reference sample times')
        if not extend and np.any(times > self.end + 1e-8):
            raise ValueError('idle candidate horizon exhausted')
        times = np.clip(times, 0., self.end)
        frame = times*self.fps
        nearest = np.rint(frame)
        on_grid = np.abs(frame-nearest) < 1e-7
        frame = np.where(on_grid, nearest, frame)
        low = np.floor(frame).astype(int)
        high = np.minimum(low+1, len(self.qpos)-1)
        alpha = (frame-low)[..., None]
        result = (1.-alpha)*self.qpos[low] + alpha*self.qpos[high]
        result[..., 3:7] = self.rotation(times.reshape(-1)).as_quat()[:, [3, 0, 1, 2]].reshape(times.shape+(4,))
        # Besides avoiding interpolation drift, preserve quaternion sign and
        # exact committed anchors when a sample is already present in the plan.
        result[on_grid] = self.qpos[nearest[on_grid].astype(int)]
        return result


def stopping_time_map(times, source_end, tail_seconds=TAIL_SECONDS):
    """Retain the prefix, then consume the last .3 s over .6 s and stop.

    Source speed is 1-3u²+2u³ on the slowed interval: continuous, within
    [0,1], with zero acceleration at both ends. G1 and X2 use this same map.
    """
    times = np.asarray(times, dtype=np.float64)
    if (not np.isfinite(times).all() or np.any(times < 0.)
            or not np.isfinite([source_end, tail_seconds]).all()
            or not 0 < tail_seconds <= source_end):
        raise ValueError('invalid idle stopping timeline')
    begin = source_end-tail_seconds
    duration = 2.*tail_seconds
    u = np.clip((times-begin)/duration, 0., 1.)
    slowed = begin + duration*(u-u**3+.5*u**4)
    return np.where(times <= begin, times, np.minimum(slowed, source_end))


def _angular_speed(matrices, dt):
    rotation = Rotation.from_matrix(matrices)
    return (rotation[:-1].inv()*rotation[1:]).magnitude()/dt


def _geometry_evidence(robot, poses, dt, *, source):
    fk = robot.sample(poses)
    feet = np.asarray(fk['feet'], dtype=np.float64)
    feet_rot = np.asarray(fk['feet_rot'], dtype=np.float64)
    clearance = np.asarray(fk['clearance'], dtype=np.float64)
    if (feet.shape != (len(poses), 2, 3) or feet_rot.shape != (len(poses), 2, 3, 3)
            or clearance.shape != (len(poses), 2)
            or not all(np.isfinite(a).all() for a in (feet, feet_rot, clearance))):
        raise ValueError('invalid idle candidate foot geometry')
    root_rot = Rotation.from_quat(poses[:, [4, 5, 6, 3]])
    evidence = dict(
        foot_clearance_min_m=clearance.min(axis=0).tolist(),
        foot_clearance_max_m=clearance.max(axis=0).tolist(),
        foot_speed_max_m_s=np.linalg.norm(np.diff(feet, axis=0)/dt, axis=2).max(axis=0).tolist(),
        foot_angular_speed_max_rad_s=[float(_angular_speed(feet_rot[:, side], dt).max()) for side in range(2)],
        root_speed_max_m_s=float(np.linalg.norm(np.diff(poses[:, :3], axis=0)/dt, axis=1).max()),
        root_angular_speed_max_rad_s=float((root_rot[:-1].inv()*root_rot[1:]).magnitude().max()/dt),
        joint_speed_max_rad_s=float(np.abs(np.diff(poses[:, 7:], axis=0)/dt).max()),
    )
    # G1's released zero-speed reference has an approximately 8 mm negative
    # geometric clearance. X2 must satisfy its much tighter retarget geometry.
    minimum = -.025 if source else -.003
    failures = []
    for reason, failed in (
        ('foot_clearance', np.any(clearance < minimum) or np.any(clearance > .015)),
        ('foot_speed', max(evidence['foot_speed_max_m_s']) > (SOURCE_FOOT_SPEED if source else FOOT_SPEED)),
        ('foot_angular_speed', max(evidence['foot_angular_speed_max_rad_s']) > FOOT_ANGULAR_SPEED),
        ('root_speed', evidence['root_speed_max_m_s'] > ROOT_SPEED),
        ('root_angular_speed', evidence['root_angular_speed_max_rad_s'] > ROOT_ANGULAR_SPEED),
        ('joint_speed', evidence['joint_speed_max_rad_s'] > JOINT_SPEED),
    ):
        if failed:
            failures.append(reason)
    return evidence, failures


@dataclass(frozen=True)
class IdleReferencePlan:
    """One immutable, absolute-time G1/X2 stopping plan with a static tail."""
    start: float
    signature: tuple
    g1_qpos: np.ndarray
    x2_qpos: np.ndarray
    x2_fps: float
    stopped_at: float

    def __post_init__(self):
        g1, x2 = _PoseSampler(self.g1_qpos, 30.), _PoseSampler(self.x2_qpos, self.x2_fps)
        object.__setattr__(self, '_g1', g1)
        object.__setattr__(self, '_x2', x2)
        object.__setattr__(self, 'g1_qpos', g1.qpos)
        object.__setattr__(self, 'x2_qpos', x2.qpos)

    @property
    def end_time(self):
        return self.start+self._x2.end

    def sample_g1(self, absolute_times):
        return self._g1.sample(np.asarray(absolute_times)-self.start, extend=True)

    def sample_x2(self, absolute_times):
        return self._x2.sample(np.asarray(absolute_times)-self.start, extend=True)

    def diagnostic(self, now):
        return dict(state='holding' if now >= self.stopped_at-1e-9 else 'settling',
                    master_start=self.start, stopped_at=self.stopped_at,
                    master_end=self.end_time, contact_evidence='reference_geometry_only')


def build_idle_plan(g1_qpos, x2_qpos, *, start, x2_fps, engine,
                    postprocessor, incoming_velocity, signature):
    """Return (plan or None, decision, fit report); reject unsuitable tails.

    Solver/invalid-data exceptions propagate. A rejected geometric candidate
    leaves the caller's successfully generated plan untouched.
    """
    decision = dict(state='candidate_rejected', tail_seconds=TAIL_SECONDS,
                    contact_evidence='reference_geometry_only')
    if postprocessor is None:
        return None, dict(decision, reasons=['postprocessor_required']), None
    if engine is None or not all(hasattr(engine, key) for key in ('src', 'dst')):
        return None, dict(decision, reasons=['geometry_unavailable']), None
    source, target = _PoseSampler(g1_qpos, 30.), _PoseSampler(x2_qpos, x2_fps)
    end = min(source.end, target.end)
    if end < TAIL_SECONDS:
        return None, dict(decision, reasons=['short_horizon']), None
    # One common 50 Hz audit grid covers the whole tail, including its ends.
    audit_times = np.linspace(end-TAIL_SECONDS, end, 16)
    audit_dt = TAIL_SECONDS/15
    evidence = {}
    reasons = []
    for name, robot, sampler, is_source in (
        ('g1', engine.src, source, True), ('x2', engine.dst, target, False),
    ):
        poses = sampler.sample(audit_times)
        evidence[name], failed = _geometry_evidence(robot, poses, audit_dt, source=is_source)
        reasons.extend(name+'_'+reason for reason in failed)
        q = poses[-1, 3:7]
        yaw = math.atan2(2*(q[0]*q[3]+q[1]*q[2]), 1.-2*(q[2]**2+q[3]**2))
        error = math.atan2(math.sin(yaw-signature[1]), math.cos(yaw-signature[1]))
        evidence[name]['terminal_heading_error_rad'] = error
        if abs(error) > HEADING_ERROR:
            reasons.append(name+'_heading_error')
    decision['evidence'] = evidence
    if reasons:
        return None, dict(decision, reasons=reasons), None

    stopped = end+TAIL_SECONDS
    duration = stopped+SETTLE_SECONDS
    gx = np.arange(math.ceil(duration*30.-1e-8)+1)/30.
    xx = np.arange(math.ceil(duration*x2_fps-1e-8)+1)/x2_fps
    g1 = source.sample(stopping_time_map(gx, end))
    desired = target.sample(stopping_time_map(xx, end))
    fitted, report = postprocessor.process(desired, 1./x2_fps, incoming_velocity)
    fitted = np.asarray(fitted, dtype=np.float64)
    if (fitted.shape != desired.shape or not np.isfinite(fitted).all()
            or not np.array_equal(fitted[:, :7], desired[:, :7])
            or not np.array_equal(fitted[0], desired[0])):
        raise ValueError('idle postprocessor changed root trajectory or committed anchor')
    # Joint feasibility alone does not preserve foot support: the second fit
    # can alter the leg chain anywhere during braking, then recover by the
    # terminal samples. Audit the entire slowed/settling interval, including
    # the grid sample immediately before its start, rather than only the end.
    braking_index = max(0, int(math.floor((end-TAIL_SECONDS)*x2_fps+1e-8)))
    postfit_geometry, failures = _geometry_evidence(
        engine.dst, fitted[braking_index:], 1./x2_fps, source=False)
    decision['postfit_geometry'] = postfit_geometry
    if failures:
        return None, dict(decision, reasons=['postfit_'+reason for reason in failures]), report
    # The final projection may need a settling interval of its own. Verify
    # its terminal is actually stationary before deliberately extending it.
    count = max(2, int(round(.2*x2_fps))+1)
    tail_speed = float(np.abs(np.diff(fitted[-count:, 7:], axis=0)*x2_fps).max())
    terminal_error = float(np.max(np.abs(fitted[-1, 7:]-desired[-1, 7:])))
    decision.update(terminal_joint_speed_max_rad_s=tail_speed,
                    terminal_joint_error_rad=terminal_error)
    if tail_speed > 1e-4 or terminal_error > 1e-5:
        return None, dict(decision, reasons=['terminal_not_settled']), report
    final_geometry, failures = _geometry_evidence(
        engine.dst, fitted[-count:], 1./x2_fps, source=False)
    decision['terminal_geometry'] = final_geometry
    if failures:
        return None, dict(decision, reasons=['terminal_'+reason for reason in failures]), report
    limits = postprocessor.limits
    velocities = np.diff(fitted[:, 7:], axis=0)*x2_fps
    acceleration = np.diff(np.vstack([incoming_velocity, velocities, np.zeros(31)]), axis=0)*x2_fps
    if (np.any(fitted[:, 7:] < limits.lower-1e-8)
            or np.any(fitted[:, 7:] > limits.upper+1e-8)
            or np.any(np.abs(velocities) > limits.velocity+1e-8)
            or np.any(np.abs(acceleration) > limits.acceleration+1e-8)):
        return None, dict(decision, reasons=['terminal_constraint_check']), report
    # Snap only the already converged final numerical tail to its last pose;
    # verify the resulting discrete velocity/acceleration, including entry.
    frozen = fitted.copy()
    frozen[-count:, 7:] = fitted[-1, 7:]
    velocity = np.diff(frozen[:, 7:], axis=0)*x2_fps
    acceleration = np.diff(np.vstack([incoming_velocity, velocity]), axis=0)*x2_fps
    if (np.any(np.abs(velocity) > limits.velocity+1e-8)
            or np.any(np.abs(acceleration) > limits.acceleration+1e-8)):
        return None, dict(decision, reasons=['terminal_snap_constraint_check']), report
    # End_time rather than the timewarp's mathematical stop includes any
    # bounded numerical settling by the original joint postprocessor.
    stopped_at = float(start+xx[-count])
    plan = IdleReferencePlan(float(start), tuple(signature), g1, frozen,
                             float(x2_fps), stopped_at)
    return plan, dict(decision, **plan.diagnostic(start), reasons=[]), report
