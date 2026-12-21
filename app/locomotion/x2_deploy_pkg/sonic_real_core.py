"""ROS-free SONIC hardware adapter. No publishers or hardware side effects."""
from __future__ import annotations

from collections import deque
from contextlib import nullcontext
from copy import deepcopy
from dataclasses import dataclass, replace
from pathlib import Path
import math
import sys
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
for folder in (ROOT / "x2_config", ROOT / "x2_config/shared", ROOT / "x2_config/deploy"):
    sys.path.insert(0, str(folder))

from joint_gains import load_gains
from sonic_gains import walking_gains, v2_parity_gains
from deploy_config import JOINT_AREAS, ALL_JOINT_NAMES
from sonic_standing_pose import STANDING_POSE_CHOICES, load_standing_pose, standing_preparation_target
from sonic_x2_planner import Command, Planner, Reference, ReferenceSampler, REPLAN_SECONDS, sample, root_yaw
from sonic_x2_planner import validate_backend_motion_mode
from sonic_x2_policy import (
    MUJOCO_JOINT_NAMES, IL_TO_MJ_DOF, MJ_TO_IL_DOF, DEFAULT_DOF, ACTION_SCALE,
    WRIST_PITCH_ROLL_INDICES,
    ProprioceptionBuffer, build_tokenizer_obs, quat_rotate_inverse, OnnxActor,
    torso_to_pelvis, standing_context, action_scale_for_tracker,
    apply_zombie_wrist_reference,
)

JOINT_NAMES = tuple(MUJOCO_JOINT_NAMES)
POLICY_DT = .02
CONTROL_DT = .005
# Use a full replan interval for computation; reference application boundaries
# and stale-reference rejection are unchanged. Never queue multiple lookaheads.
PLANNER_LEAD_SECONDS = REPLAN_SECONDS
WRISTS = np.array([i for i, name in enumerate(JOINT_NAMES) if "wrist" in name])
_TIMING_INIT_LOCK = threading.Lock()


class TrackerCycleTiming:
    """Wall/thread-CPU checkpoints; instrumentation never writes to a log."""

    def __init__(self, started, cpu_started):
        self.started = self.last_wall = started
        self.cpu_started = self.last_cpu = cpu_started
        self.phases = {}

    def mark(self, name):
        wall, cpu = time.monotonic(), time.thread_time()
        self.phases[name] = {
            "wall_seconds": wall - self.last_wall,
            "cpu_seconds": cpu - self.last_cpu,
        }
        self.last_wall, self.last_cpu = wall, cpu
        return wall, cpu


def parse_joint_pd_overrides(overrides=None):
    """Validate repeatable absolute JOINT/KP/KD triples before ROS startup."""
    parsed = {}
    for values in overrides or ():
        if not isinstance(values, (tuple, list)) or len(values) != 3:
            raise ValueError('--joint-pd requires JOINT KP KD')
        name, kp, kd = values
        if name not in JOINT_NAMES:
            raise ValueError(f'--joint-pd: unknown joint {name!r}; use its full joint name')
        if name in parsed:
            raise ValueError(f'--joint-pd: duplicate joint {name!r}')
        try:
            kp, kd = float(kp), float(kd)
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError(f'--joint-pd {name}: KP and KD must be finite nonnegative numbers') from error
        if not np.isfinite([kp, kd]).all() or kp < 0 or kd < 0:
            raise ValueError(f'--joint-pd {name}: KP and KD must be finite nonnegative numbers')
        parsed[name] = (kp, kd)
    return parsed


def checked_gains(profile="sonic", *, joint_pd_overrides=None):
    """Select profile gains and override only the named Tracker PD endpoints."""
    gains = load_gains()
    if profile == "sonic":
        gains["rl_kp"], gains["rl_kd"] = walking_gains(JOINT_NAMES)
    elif profile == "sonic-v2":
        gains["rl_kp"], gains["rl_kd"] = v2_parity_gains(JOINT_NAMES)
    elif profile != "original":
        raise ValueError(f"Unknown PD profile: {profile}")
    gains["profile"] = profile
    gains["joint_pd_overrides"] = {}
    for name, (kp, kd) in parse_joint_pd_overrides(joint_pd_overrides).items():
        gains["joint_pd_overrides"][name] = dict(
            profile_kp=gains["rl_kp"][name], profile_kd=gains["rl_kd"][name], kp=kp, kd=kd)
        gains["rl_kp"][name], gains["rl_kd"][name] = kp, kd
    expected = set(JOINT_NAMES)
    if set(ALL_JOINT_NAMES) != expected or len(ALL_JOINT_NAMES) != 31:
        raise ValueError("HAL must contain exactly the 31 SONIC joints")
    for key in ("rl_kp", "rl_kd", "standup_kp", "standup_kd", "damping_kd_map"):
        if set(gains[key]) != expected:
            raise ValueError(f"{key}: joint names do not match SONIC")
        if not all(np.isfinite(v) and v >= 0 for v in gains[key].values()):
            raise ValueError(f"{key}: invalid gain")
    return gains


def vector(value, n, label):
    value = np.asarray(value, dtype=np.float64)
    if value.shape != (n,) or not np.isfinite(value).all():
        raise ValueError(f"Invalid {label}: expected {n} finite values")
    return value.copy()


@dataclass(frozen=True)
class Snapshot:
    positions: np.ndarray
    velocities: np.ndarray
    quat: np.ndarray
    gyro: np.ndarray
    oldest: float
    ipc_written_at: float | None = None  # Diagnostic only; never replaces source freshness.
    joint_receipt_at: np.ndarray | None = None
    imu_receipt_at: float | None = None
    generation: int | None = None  # Parent-local identity, not a freshness timestamp.


class Sensors:
    """Assemble by joint name, including head; track each sample's receipt time."""
    def __init__(self, imu_body="torso", mount_xyzw=(0., 0., 0., 1.)):
        if imu_body not in ("torso", "pelvis"):
            raise ValueError("imu_body must be torso or pelvis")
        self.imu_body = imu_body
        self.mount = vector(mount_xyzw, 4, "IMU mount quaternion")
        if not np.isclose(np.linalg.norm(self.mount), 1., atol=1e-3):
            raise ValueError("IMU mount quaternion must have unit norm")
        # Mount is fixed configuration, not a per-sample measurement. Keep
        # measured quaternion normalization and the original Rotation product.
        self._mount_rotation = Rotation.from_quat(self.mount)
        self._mount_inverse = self._mount_rotation.inv()
        self._joint_name_set = frozenset(JOINT_NAMES)
        self.lock = threading.Lock()
        self.joints = {}
        self.imu = None
        self.generation = 0
        self._waist_names = tuple(n for n in JOINT_NAMES if n.startswith('waist_'))
        self._frame_cache = None

    def put_joints(self, rows, now):
        update = {}
        for name, pos, vel in rows:
            if name not in self._joint_name_set:
                continue
            if (name in update or not math.isfinite(pos)
                    or not math.isfinite(vel) or not math.isfinite(now)):
                raise ValueError(f"Invalid/duplicate joint sample: {name}")
            update[name] = (float(pos), float(vel), float(now))
        with self.lock:
            self.joints.update(update)
            if update:
                self.generation += 1

    def put_imu(self, quat, gyro, now):
        q, w = vector(quat, 4, "IMU quaternion"), vector(gyro, 3, "IMU gyro")
        norm = float(np.linalg.norm(q))
        # Same np.isclose(norm, 1, atol=.02) boundary, including its 1e-5 rtol.
        if not math.isclose(norm, 1., rel_tol=0., abs_tol=.02 + 1e-5):
            raise ValueError("Invalid IMU quaternion norm")
        q /= norm
        # Owned receipt arrays never change. Snapshots still return private
        # writable copies; immutable inputs make frame-cache reuse safe.
        q.flags.writeable = w.flags.writeable = False
        with self.lock:
            self.imu = q, w, float(now)
            self.generation += 1

    def snapshot(self, now, timeout):
        with self.lock:
            if self.imu is None:
                raise RuntimeError("Waiting for all 31 joint states and IMU")
            try:
                rows = np.array([self.joints[n] for n in JOINT_NAMES])
            except KeyError:
                raise RuntimeError("Waiting for all 31 joint states and IMU") from None
            imu = self.imu
            waist = (tuple(self.joints[n][:2] for n in self._waist_names)
                     if self.imu_body == 'torso' else None)
            cache = self._frame_cache
            cached = cache is not None and cache[0] is imu and cache[1] == waist
            quat, gyro = (cache[2:4] if cached else imu[:2])
            quat, gyro = quat.copy(), gyro.copy()
            stamp = imu[2]
            generation = self.generation
        oldest = min(stamp, float(rows[:, 2].min()))
        if now - oldest > timeout or oldest > now + .001:
            raise RuntimeError("Joint/IMU samples are stale")
        if not cached:
            if self.imu_body == "torso":
                quat, gyro = torso_to_pelvis(quat, gyro, rows[:, 0], rows[:, 1],
                                             imu_to_torso_xyzw=self.mount)
            else:
                quat = (Rotation.from_quat(quat[[1, 2, 3, 0]]) * self._mount_inverse).as_quat()[[3, 0, 1, 2]]
                gyro = self._mount_rotation.apply(gyro)
            if not imu[0].flags.writeable and not imu[1].flags.writeable:
                # Key includes torso's waist q/dq; every joint/IMU receipt is
                # still checked above on every read. Concurrent readers can
                # replace this complete cache, never another snapshot's data.
                self._frame_cache = (imu, waist, quat.copy(), gyro.copy())
        return Snapshot(rows[:, 0], rows[:, 1], quat, gyro, oldest,
                        joint_receipt_at=rows[:, 2].copy(), imu_receipt_at=float(stamp),
                        generation=generation)


def check_tilt(snapshot, max_degrees):
    gravity = quat_rotate_inverse(snapshot.quat, np.array([0., 0., -1.]))
    tilt = np.degrees(np.arccos(np.clip(-gravity[2], -1., 1.)))
    if tilt > max_degrees:
        raise RuntimeError(f"Pelvis tilt {tilt:.1f} exceeds {max_degrees:.1f} deg")


def _joint_limit_check_mask(checked_joints):
    if checked_joints is None:
        return np.ones(len(JOINT_NAMES), dtype=bool)
    mask = np.asarray(checked_joints)
    if mask.shape != (len(JOINT_NAMES),) or mask.dtype.kind != 'b' or not mask.any():
        raise ValueError('Joint limit check mask must select at least one of 31 joints')
    return mask.copy()


def check_joint_limits(positions, limits, *, checked_joints=None):
    """Physical measurements/preparation poses, not virtual policy PD targets."""
    positions = vector(positions, len(JOINT_NAMES), "physical joint positions")
    outside = (positions < limits[:, 0]) | (positions > limits[:, 1])
    if checked_joints is not None:
        outside &= _joint_limit_check_mask(checked_joints)
    if outside.any():
        index = int(np.flatnonzero(outside)[0])
        raise RuntimeError(
            f"Physical joint outside model joint limits: {JOINT_NAMES[index]} "
            f"{positions[index]:.4f} rad, range {limits[index].tolist()}"
        )


class HandoffJointRecovery:
    """Admit the captured pose, never enlarge its measured limit excursion.

    Each joint returns to strict model bounds as soon as it is observed inside.
    This temporary envelope is not a new hardware limit or a PD target clamp.
    The FSM also requires checked joints to recover before ACTIVE and enforces
    its timeout. Explicit angle-check exemptions retain finite measurements and
    initial-excursion diagnostics, but do not block HANDOFF recovery readiness.
    """

    def __init__(self, positions, limits, *, checked_joints=None):
        positions = vector(positions, len(JOINT_NAMES), "handoff joint positions")
        self.limits = np.array(limits, dtype=np.float64, copy=True)
        if (self.limits.shape != (len(JOINT_NAMES), 2)
                or not np.isfinite(self.limits).all()
                or np.any(self.limits[:, 0] > self.limits[:, 1])):
            raise ValueError("Invalid handoff model joint limits")
        self.checked_joints = _joint_limit_check_mask(checked_joints)
        self.checked_joints.flags.writeable = False
        self.bounds = self.limits.copy()
        self.bounds[:, 0] = np.minimum(self.bounds[:, 0], positions)
        self.bounds[:, 1] = np.maximum(self.bounds[:, 1], positions)
        self.initial_excursions = [
            {"joint": JOINT_NAMES[int(i)], "actual_rad": float(positions[i]),
             "model_range_rad": self.limits[i].tolist(),
             "excess_rad": float(max(self.limits[i, 0] - positions[i],
                                     positions[i] - self.limits[i, 1]))}
            for i in np.flatnonzero(np.any(self.bounds != self.limits, axis=1))
        ]

    def check(self, positions):
        positions = vector(positions, len(JOINT_NAMES), "handoff joint positions")
        outside = self.checked_joints & (
            (positions < self.bounds[:, 0]) | (positions > self.bounds[:, 1]))
        if outside.any():
            i = int(np.flatnonzero(outside)[0])
            raise RuntimeError(
                f"Physical joint outside handoff recovery joint limits: {JOINT_NAMES[i]} "
                f"{positions[i]:.4f} rad, allowed {self.bounds[i].tolist()}, "
                f"model {self.limits[i].tolist()}; new or enlarged excursion"
            )
        inside = (positions >= self.limits[:, 0]) & (positions <= self.limits[:, 1])
        self.bounds[inside] = self.limits[inside]
        return bool(inside[self.checked_joints].all())

    @property
    def pending_joints(self):
        return [JOINT_NAMES[int(i)] for i in
                np.flatnonzero(self.checked_joints & np.any(self.bounds != self.limits, axis=1))]


def preparation_target(start, target, fraction):
    """Smooth direct transition to neutral stance; no back-hands detour."""
    a = float(np.clip(fraction, 0., 1.))
    a = a * a * (3 - 2 * a)
    return (1 - a) * start + a * target


def blend_pd_commands(start, destination, blend):
    """Blend position-PD laws, not independent positions and stiffnesses.

    Commands contain rows [position, Kp, Kd], with zero commanded velocity
    and feedforward effort. At the same measured q/dq, the encoded PD torque
    is (1-a)*tau_start + a*tau_destination. A position-only interpolation
    would add a*(1-a)*(Kp_start-Kp_end)*(q_end-q_start) to that torque.
    This identity is before any downstream saturation or driver filtering.
    """
    start = np.asarray(start, dtype=np.float64)
    destination = np.asarray(destination, dtype=np.float64)
    if (start.shape != (3, len(JOINT_NAMES)) or destination.shape != start.shape
            or not np.isfinite(start).all() or not np.isfinite(destination).all()
            or np.any(start[1:] < 0.) or np.any(destination[1:] < 0.)):
        raise ValueError("Invalid handoff PD command: expected finite position and nonnegative gains")
    a = float(blend)
    if not np.isfinite(a) or not 0. <= a <= 1.:
        raise ValueError("Handoff PD blend must be in [0, 1]")
    # Preserve exact endpoint packets, including zero-stiffness joints.
    if a == 0.:
        return start.copy()
    if a == 1.:
        return destination.copy()
    command = (1. - a) * start + a * destination
    # For zero Kp the position has no PD effect; keep its bounded interpolation.
    weighted_position = ((1. - a) * start[1] * start[0]
                         + a * destination[1] * destination[0])
    np.divide(weighted_position, command[1], out=command[0], where=command[1] > 0.)
    if not np.isfinite(command).all():
        raise ValueError("Nonfinite handoff PD blend")
    return command


def handoff_metrics(snapshot, target, reference_quat, controlled):
    target = vector(target, len(JOINT_NAMES), "handoff target")
    controlled = np.asarray(controlled, dtype=bool)
    if controlled.shape != (len(JOINT_NAMES),) or not controlled.any():
        raise ValueError("handoff controlled mask must select at least one of 31 joints")
    signed_error = snapshot.positions - target
    controlled_indices = np.flatnonzero(controlled)
    order = controlled_indices[np.argsort(np.abs(signed_error[controlled_indices]))[::-1]]
    worst = int(order[0])
    top_errors = [
        {
            "joint": JOINT_NAMES[int(index)],
            "actual_rad": float(snapshot.positions[index]),
            "target_rad": float(target[index]),
            "signed_error_rad": float(signed_error[index]),
            "abs_error_rad": float(abs(signed_error[index])),
        }
        for index in order[:5]
    ]
    # Compare gravity in each pelvis frame. Independent world-yaw rotations
    # leave these vectors unchanged; a heading offset is not pelvis tilt.
    down = np.array([0., 0., -1.])
    actual_gravity = quat_rotate_inverse(snapshot.quat, down)
    expected_gravity = quat_rotate_inverse(reference_quat, down)
    tilt_error = np.arccos(np.clip(np.dot(actual_gravity, expected_gravity), -1., 1.))
    return {"joint_error_rad": float(abs(signed_error[worst])),
            "worst_joint": JOINT_NAMES[worst],
            "worst_actual_rad": float(snapshot.positions[worst]),
            "worst_target_rad": float(target[worst]),
            "worst_signed_error_rad": float(signed_error[worst]),
            "top_joint_errors": top_errors,
            "joint_speed_rad_s": float(np.max(np.abs(snapshot.velocities)[controlled])),
            "root_error_deg": float(np.rad2deg(tilt_error)),
            "root_gyro_rad_s": float(np.linalg.norm(snapshot.gyro))}


def handoff_stability_failures(metrics, joints_ready, root_tolerance):
    """One predicate for ACTIVE readiness and its reported unmet conditions."""
    failures = [] if joints_ready else ["joint_limits"]
    for key, limit in (("joint_speed_rad_s", .2), ("root_error_deg", root_tolerance),
                       ("root_gyro_rad_s", .1)):
        if not metrics[key] <= limit:
            failures.append(key)
    return failures


def handoff_command_diagnostics(snapshot, preparation_target, published, reference_quat):
    """Bounded failure-only evidence; nominal PD is not measured motor torque."""
    measured, velocity = snapshot.positions, snapshot.velocities
    preparation_error = measured - preparation_target
    command_error = published[0] - measured
    # Include both kinds of discrepancy; a joint can have a large preparation
    # error while correctly following a different current Tracker setpoint.
    indices = list(dict.fromkeys([
        *np.argsort(np.abs(preparation_error))[::-1][:5],
        *np.argsort(np.abs(command_error))[::-1][:5],
    ]))
    nominal = published[1] * command_error - published[2] * velocity
    return {
        "basis": "last_encoded_publication; nominal_PD_before_driver_limits_not_measured_torque",
        "selection": "top_5_preparation_errors_union_top_5_published_target_errors",
        "sensor_oldest_receipt_at": float(snapshot.oldest),
        "tracker_reference_sample": "not_recorded; published_target_is_a_PD_setpoint_not_reference_pose",
        "pelvis_quat_wxyz": snapshot.quat.tolist(),
        "prepared_reference_quat_wxyz": np.asarray(reference_quat).tolist(),
        "joints": [
            {"joint": JOINT_NAMES[int(i)], "actual_rad": float(measured[i]),
             "velocity_rad_s": float(velocity[i]),
             "preparation_target_rad": float(preparation_target[i]),
             "published_target_rad": float(published[0, i]),
             "published_target_error_rad": float(command_error[i]),
             "kp": float(published[1, i]), "kd": float(published[2, i]),
             "nominal_pd_torque_nm": float(nominal[i])}
            for i in indices
        ],
    }


def keyboard_command(cmd, key):
    """Translation/mode keys; Q/E shift a heading target in the runtime."""
    changes = {"w": ("vx", .1, -.3, 1.), "s": ("vx", -.1, -.3, 1.),
               "a": ("vy", .1, -.8, .8), "d": ("vy", -.1, -.8, .8)}
    key = key.lower()
    if key in changes:
        field, delta, low, high = changes[key]
        cmd = replace(cmd, **{field: round(float(np.clip(getattr(cmd, field) + delta, low, high)), 6)})
    elif key in ("1", "2", "3"):
        cmd = replace(cmd, motion_mode=int(key))
    elif key == "x":
        cmd = Command(height=cmd.height, motion_mode=cmd.motion_mode)
    cmd.intent()
    return cmd


def target_from_action(action_il, tracker_variant="current"):
    action = np.clip(vector(action_il, 31, "tracker action")[MJ_TO_IL_DOF], -20., 20.)
    if tracker_variant == 'current':
        action[WRISTS] = 0.
    return action.astype(np.float32), DEFAULT_DOF + action * action_scale_for_tracker(tracker_variant)


class TargetLimiter:
    """Validate PD targets; optional legacy clamps change the learned PD law."""
    def __init__(self, limits, max_delta=None, mode="training"):
        self.limits = np.asarray(limits, dtype=float)
        if self.limits.shape != (31, 2) or not np.isfinite(self.limits).all():
            raise ValueError("Need 31 finite joint ranges")
        if (np.any(self.limits[:, 0] >= self.limits[:, 1])
                or (max_delta is not None and not 0 < max_delta <= .5)):
            raise ValueError("Invalid target limits/delta")
        self.max_delta = max_delta
        if mode not in ("training", "joint-range"):
            raise ValueError("Unknown policy target mode")
        self.mode = mode
        self.previous = None

    def reset(self, pos):
        self.previous = vector(pos, 31, "initial target")
        if np.any(self.previous < self.limits[:, 0]) or np.any(self.previous > self.limits[:, 1]):
            raise ValueError("Initial target is outside joint limits")

    def apply(self, target):
        target = vector(target, 31, "joint target")
        if self.previous is None:
            raise RuntimeError("Target limiter must be initialized")
        # A policy PD setpoint is not a requested physical joint position.
        # Clipping it changes torque = KP*(target-q)-KD*dq and the closed loop.
        bounded = (np.clip(target, self.limits[:, 0], self.limits[:, 1])
                   if self.mode == "joint-range" else target.copy())
        if self.max_delta is not None:
            bounded = self.previous + np.clip(bounded - self.previous, -self.max_delta, self.max_delta)
        self.previous = bounded.copy()
        return bounded


class StopLatch:
    """No inference lock: once requested, control cannot be rearmed."""
    def __init__(self):
        self.event = threading.Event()
        self.reason = ""

    def request(self, reason):
        self.reason = self.reason or str(reason)
        self.event.set()


def next_tracker_due(now, due):
    """Never burst catch-up: each action gets a full 20 ms interval."""
    if now - due > POLICY_DT:
        raise RuntimeError("Tracker missed a full policy interval")
    return now + POLICY_DT


def heading_at(initial_yaw, events, boundary, steps=()):
    """Integrate user yaw rates at their acquisition times, then extrapolate
    the latest known rate to the future replan boundary. Recompute from epoch
    so a key received after an earlier lookahead plan still counts correctly.
    Discrete heading steps add an angle once, never a continuing angular rate.
    """
    yaw, previous_time, rate = float(initial_yaw), 0., 0.
    for when, next_rate in events:
        if when > boundary:
            break
        yaw += rate * (when - previous_time)
        previous_time, rate = when, next_rate
    return yaw + rate * (boundary - previous_time) + sum(delta for when, delta in steps if when <= boundary)


class SonicRuntime:
    """Independent planner/tracker workers; the ROS publisher never runs ONNX.

    Plan one full 16/30 s interval ahead of each replan boundary. Swap only at
    that boundary, preserving the previous reference until then. A missed
    deadline is a latched stop, never extrapolation beyond known references.
    """
    reference_fps = 30.
    replan_seconds = REPLAN_SECONDS
    planner_lead_seconds = PLANNER_LEAD_SECONDS
    planner_check_budget = .2
    planner_backend = 'x2'
    g1_planner_worker = 'thread'

    def __init__(self, planner_path, tracker_path, assets_path, mode=1, seed=1234,
                 max_target_delta=None, sensor_timeout=.1, target_mode="training",
                 planner_backend='x2', retarget_options=None, g1_planner_worker='thread',
                 x2_onnx_threads=4, tracker_variant="current", x2_onnx_provider='cpu',
                 zero_speed_policy='generated', zero_speed_blend_seconds=.8,
                 standing_pose='reference'):
        validate_backend_motion_mode(Command(motion_mode=mode), planner_backend)
        action_scale_for_tracker(tracker_variant)  # Validate before opening either ONNX model.
        self.tracker_variant = tracker_variant
        if standing_pose not in STANDING_POSE_CHOICES:
            raise ValueError(f'Unknown standing pose: {standing_pose}')
        if standing_pose != 'reference' and planner_backend != 'x2':
            raise ValueError('Standing pose anchors require the native X2 backend')
        if standing_pose != 'reference' and tracker_variant != 'v16ft8-45000-g1':
            raise ValueError('g1teleop-v3 standing pose requires the author v16 Tracker/model profile')
        self.standing_pose = standing_pose
        if zero_speed_policy not in ('generated', 'hold'):
            raise ValueError('Zero-speed policy must be generated or hold')
        if planner_backend != 'x2' and zero_speed_policy != 'generated':
            raise ValueError('Zero-speed standing hold requires the native X2 backend')
        if (not np.isfinite(zero_speed_blend_seconds)
                or not .2 <= zero_speed_blend_seconds <= 1.6):
            raise ValueError('Zero-speed blend must be between 0.2 and 1.6 seconds')
        self.zero_speed_policy = zero_speed_policy
        self.zero_speed_blend_seconds = zero_speed_blend_seconds
        self.standing_hold_requested = False
        if g1_planner_worker not in ('thread', 'process'):
            raise ValueError('G1 planner worker must be thread or process')
        if g1_planner_worker == 'process' and planner_backend != 'g1-retarget':
            raise ValueError('Process G1 planner requires the g1-retarget backend')
        if planner_backend != 'x2' and x2_onnx_threads != 4:
            raise ValueError('X2 ONNX thread setting requires the X2 planner backend')
        if x2_onnx_provider not in ('cpu', 'cuda'):
            raise ValueError('X2 ONNX provider must be cpu or cuda')
        if planner_backend != 'x2' and x2_onnx_provider != 'cpu':
            raise ValueError('X2 ONNX provider setting requires the X2 planner backend')
        self.g1_planner_worker = g1_planner_worker
        with (nullcontext(assets_path) if isinstance(assets_path, dict)
              else np.load(assets_path, allow_pickle=False)) as data:
            if tuple(data["joint_names"].tolist()) != JOINT_NAMES:
                raise ValueError("Asset joint ordering mismatch")
            self.seed_context = standing_context()
            self.limiter = TargetLimiter(data["joint_limits"], max_target_delta, mode=target_mode)
            pose_metadata = dict(profile='reference', preparation_source='generated_reference_start')
            if standing_pose != 'reference':
                pose, pose_metadata = load_standing_pose(standing_pose, JOINT_NAMES, self.limiter.limits)
                self.seed_context = np.repeat(pose[None], 4, axis=0)
        if self.seed_context.shape != (4, 38):
            raise ValueError("Seed must contain four 30 Hz poses")
        self.planner_backend = planner_backend
        self.pipeline = None
        self.backend_metadata = {'backend': planner_backend, 'reference_fps': self.reference_fps}
        if planner_backend == 'x2':
            planner_options = {}
            if x2_onnx_threads != 4:
                planner_options['onnx_threads'] = x2_onnx_threads
            if x2_onnx_provider != 'cpu':
                planner_options['execution_provider'] = x2_onnx_provider
            self.planner = Planner(Path(planner_path), seed, **planner_options)
            self.backend_metadata['x2_onnx_threads'] = x2_onnx_threads
            self.backend_metadata['x2_onnx_provider'] = x2_onnx_provider
            self.backend_metadata['x2_onnx_active_providers'] = getattr(self.planner, 'active_providers', None)
            self.backend_metadata['planner_seed'] = (
                int(seed) if getattr(self.planner, 'mode_seed_inputs', True) else None)
            self.backend_metadata['planner_seed_policy'] = (
                'fixed_per_prediction' if getattr(self.planner, 'mode_seed_inputs', True)
                else 'graph_has_no_seed_input')
            self.backend_metadata['zero_speed_policy'] = zero_speed_policy
            self.backend_metadata['zero_speed_blend_seconds'] = zero_speed_blend_seconds
        elif planner_backend == 'g1-retarget':
            self.pipeline = self.create_g1_pipeline(planner_path, seed, self.limiter.limits, retarget_options)
            self.planner = self.pipeline.planner
            self.reference_fps = self.pipeline.reference_fps
            self.replan_seconds = self.pipeline.replan_seconds
            self.planner_lead_seconds = self.pipeline.lead_seconds
            self.planner_check_budget = self.pipeline.check_budget_seconds
            self.backend_metadata = self.pipeline.metadata
        else:
            raise ValueError('Unknown planner backend: ' + str(planner_backend))
        self.backend_metadata['standing_pose'] = pose_metadata
        self.backend_metadata['tracker_variant'] = tracker_variant
        self.backend_metadata['head_target_source'] = (
            'reference' if tracker_variant == 'v16ft8-45000-g1' else 'policy')
        self.backend_metadata['wrist_target_source'] = (
            'reference_pitch_roll' if tracker_variant == 'v16ft8-45000-g1' else 'fixed')
        self.zombie_wrist_reference = (planner_backend == 'g1-retarget' and mode == 24
            and self.backend_metadata.get('options', {}).get('g1_zombie_arm_profile', 'reach') == 'reach')
        if self.zombie_wrist_reference:
            self.backend_metadata['zombie_left_wrist_target_source'] = 'styled_yaw_pitch_reference'
            self.backend_metadata['wrist_target_source'] += '_with_zombie_left_wrist_reference'
        self.backend_metadata['tokenizer_future_velocity_mode'] = (
            'future-grid' if tracker_variant == 'v16ft8-45000-g1' else 'source-fps')
        try:
            self.actor = self.create_actor(tracker_path)
        except BaseException:
            if g1_planner_worker == 'process' and self.pipeline is not None:
                self.pipeline.close()
            raise
        self.command = Command(motion_mode=mode)
        self.sensor_timeout = sensor_timeout
        self.lock = threading.Lock()
        self.stop = StopLatch()
        self.paused = threading.Event()
        self.tracking_active = False
        self.prepared = threading.Event()
        self.threads = []
        self.output = None
        self.history = ProprioceptionBuffer()
        self.last_action = np.zeros(31, np.float32)
        self.plans = deque(maxlen=3)
        self.reference = None
        self.heading_events = []
        self.heading_steps = []
        self.heading_step_enabled = False
        self.tracker_timings = []
        self._init_timing_diagnostics()

    def _init_timing_diagnostics(self):
        # Publish the lock last, after every field exists. This also makes
        # lazy initialization safe for concurrently used test runtimes.
        with _TIMING_INIT_LOCK:
            if hasattr(self, "_timing_lock"):
                return
            self._tracker_cycles = deque(maxlen=256)
            self._external_timings = deque(maxlen=256)
            self._planner_cycles = deque(maxlen=256)
            self._planner_warmups = []
            self._planner_progress = None
            self.planner_cycle_count = 0
            self.tracker_cycle_count = 0
            self.tracker_successful_outputs = 0
            self._timing_lock = threading.Lock()

    def record_external_timing(self, label, start, end, cpu_seconds):
        """Record a completed operation in the same monotonic clock domain."""
        if not hasattr(self, "_timing_lock"):
            self._init_timing_diagnostics()
        record = {"label": str(label), "started": float(start), "finished": float(end),
                  "wall_seconds": float(end - start), "cpu_seconds": float(cpu_seconds)}
        with self._timing_lock:
            self._external_timings.append(record)

    def tracker_diagnostics(self):
        """Return a detached, JSON-serializable bounded diagnostic snapshot."""
        if not hasattr(self, "_timing_lock"):
            self._init_timing_diagnostics()
        with self._timing_lock:
            return deepcopy({"cycles": list(self._tracker_cycles),
                             "joint_names": list(JOINT_NAMES),
                             "external_timings": list(self._external_timings),
                             "cycle_count": self.tracker_cycle_count,
                             "successful_outputs": self.tracker_successful_outputs})

    def planner_diagnostics(self):
        if not hasattr(self, "_timing_lock"):
            self._init_timing_diagnostics()
        with self._timing_lock:
            return deepcopy({"lead_seconds": self.planner_lead_seconds,
                             "backend": self.planner_backend,
                             "reference_fps": self.reference_fps,
                             "replan_seconds": self.replan_seconds,
                             "warmups": self._planner_warmups,
                             "progress": self._planner_progress,
                             "cycle_count": self.planner_cycle_count,
                             "cycles": list(self._planner_cycles),
                             "standing_hold": (self.reference.standing_diagnostics()
                                 if getattr(self, 'reference', None) is not None
                                 and hasattr(self.reference, 'standing_diagnostics') else None)})

    def planner_progress(self, stage, record):
        """Small progress snapshot, including a plan still computing at stop."""
        with self._timing_lock:
            self._planner_progress = dict(record, stage=stage, observed=time.monotonic())

    def warmup_planner(self, context):
        """Exercise available Planner inputs before control, discarding poses.

        Preparing a generated zero-speed reference already exercises idle.
        A fixed standing anchor needs an additional discarded idle warmup.
        Warm modes 1/2/3 and any selected G1 style, or one velocity intent otherwise.
        These calls do not change the command, heading or active reference.
        """
        mode_input = getattr(getattr(self, 'planner', None), 'mode_seed_inputs', True)
        modes = (1, 2, 3) if mode_input else (1,)
        if getattr(self, 'planner_backend', 'x2') == 'g1-retarget' and self.command.motion_mode not in modes:
            modes = (*modes, self.command.motion_mode)
        if getattr(self, 'standing_pose', 'reference') != 'reference':
            modes = (0, *modes)
        for mode in modes:
            if self.paused.is_set() or self.stop.event.is_set():
                return
            command = Command(vx=.1 if mode else 0., height=self.command.height,
                              motion_mode=mode or self.command.motion_mode)
            started = time.monotonic()
            frames = (self.pipeline.warmup(context.copy(), command) if getattr(self, 'pipeline', None)
                      else self.planner.horizon(context.copy(), command))
            with self._timing_lock:
                self._planner_warmups.append({"mode": mode, "frames": len(frames),
                                             "wall_seconds": time.monotonic() - started})

    def _record_tracker_cycle(self, timing, scheduled, outcome, finished, cpu_finished):
        with self._timing_lock:
            if outcome == "published":
                self.tracker_successful_outputs += 1
            record = {
                "cycle": self.tracker_cycle_count,
                "scheduled": scheduled, "started": timing.started, "finished": finished,
                "wakeup_delay_seconds": max(0., timing.started - scheduled),
                "wall_seconds": finished - timing.started,
                "cpu_seconds": cpu_finished - timing.cpu_started,
                "successful_outputs": self.tracker_successful_outputs,
                "outcome": outcome, "phases": dict(timing.phases),
                "reference_detail": dict(getattr(self, "_reference_detail", {})),
                "overlapping_external_timings": [
                    dict(item) for item in self._external_timings
                    if item["started"] < finished and item["finished"] > timing.started
                ],
            }
            if hasattr(timing, 'output_commit_check'):
                record['output_commit_check'] = dict(timing.output_commit_check)
            if hasattr(timing, 'sensor_acquired_at'):
                record['sensor_acquired_at'] = timing.sensor_acquired_at
                record['sensor_oldest_receipt_at'] = timing.sensor_oldest_receipt_at
                record['sensor_age_at_acquisition_seconds'] = (
                    timing.sensor_acquired_at - timing.sensor_oldest_receipt_at)
                record['sensor_age_at_output_check_seconds'] = (
                    finished - timing.sensor_oldest_receipt_at)
                if timing.sensor_ipc_written_at is not None:
                    record['sensor_ipc_written_at'] = timing.sensor_ipc_written_at
                    record['sensor_age_at_ipc_write_seconds'] = (
                        timing.sensor_ipc_written_at - timing.sensor_oldest_receipt_at)
                    record['sensor_ipc_age_at_acquisition_seconds'] = (
                        timing.sensor_acquired_at - timing.sensor_ipc_written_at)
                if getattr(timing, 'joint_receipt_at', None) is not None:
                    record['joint_receipt_at'] = timing.joint_receipt_at.tolist()
                if getattr(timing, 'imu_receipt_at', None) is not None:
                    record['imu_receipt_at'] = float(timing.imu_receipt_at)
            if hasattr(timing, 'inference_snapshot'):
                state = timing.inference_snapshot
                record['inference_input'] = {
                    'q': state.positions.tolist(), 'dq': state.velocities.tolist(),
                    'quat': state.quat.tolist(), 'gyro': state.gyro.tolist(),
                    'reference_qpos_0': timing.reference_pose.tolist(),
                    'basis': 'measured input acquired by Tracker; reference frame at cycle time',
                }
            self._tracker_cycles.append(record)
        self.tracker_timings.append((record["wall_seconds"], record["cpu_seconds"]))
        return record

    def clock(self):
        return time.monotonic()

    def create_actor(self, tracker_path):
        return OnnxActor(str(tracker_path))

    def create_g1_pipeline(self, *args):
        if self.g1_planner_worker == 'process':
            from sonic_planner_worker import ProcessG1Pipeline
            return ProcessG1Pipeline(*args)
        from sonic_deploy_planner import G1DeployPipeline
        return G1DeployPipeline(*args)

    def poll(self):
        if self.g1_planner_worker == 'process' and not self.stop.event.is_set():
            try:
                self.pipeline.worker.check()
            except Exception as exc:
                self.stop.request(f'Planner process: {exc}')

    def warmup(self, snapshot):
        self.infer(self.reference.window(0.), snapshot, None)

    def output_guard(self):
        return self.lock

    def accept_output(self, stamp, target, timing=None):
        self.output = (stamp, target)

    def set_command(self, command):
        validate_backend_motion_mode(command, getattr(self, 'planner_backend', 'x2'))
        with self.lock:
            if hasattr(self, "epoch") and command.yaw_rate != self.command.yaw_rate:
                self.heading_events.append((self.clock() - self.epoch, command.yaw_rate))
            if (max(abs(command.vx), abs(command.vy), abs(command.yaw_rate)) > 1e-6
                    or abs(command.height - self.command.height) > 1e-6):
                self.standing_hold_requested = False
            self.command = command

    def get_command(self):
        with self.lock:
            return self.command

    def pause(self):
        """Cancel policy work without latching a process exit; never wait here."""
        self.paused.set()
        self.tracking_active = False
        self.prepared.clear()
        with self.lock:
            self.command = Command(height=self.command.height, motion_mode=self.command.motion_mode)
            self.heading_step_enabled = False
            self.standing_hold_requested = False
            self.output = None

    def begin_preparation(self):
        """Rearm only after every previous worker has finished unwinding."""
        if (self.g1_planner_worker == 'process' and self.pipeline.worker.busy):
            return False
        if self.stop.event.is_set() or any(thread.is_alive() for thread in self.threads):
            return False
        self.threads.clear()
        self.prepared.clear()
        self.tracking_active = False
        self.history.reset()
        self.last_action[:] = 0.
        with self.lock:
            self.output = None
            self.plans.clear()
            self.heading_events = []
            self.heading_steps = []
            self.heading_step_enabled = False
            self.standing_hold_requested = False
            self.command = Command(height=self.command.height, motion_mode=self.command.motion_mode)
            if hasattr(self, "epoch"):
                del self.epoch
        self.paused.clear()
        return True

    def shift_heading(self, delta):
        """Increment the fixed world-heading goal; never mutate a queued plan."""
        if not np.isfinite(delta):
            raise ValueError("Heading increment must be finite")
        with self.lock:
            if not hasattr(self, "epoch") or self.stop.event.is_set():
                raise RuntimeError("Heading keys require an active runtime")
            now = self.clock() - self.epoch
            self.heading_events.append((now, 0.))
            self.command = replace(self.command, yaw_rate=0., mode_override=None)
            self.heading_steps.append((now, float(delta)))
            self.heading_step_enabled = True
            self.standing_hold_requested = False
            return heading_at(self.initial_heading, self.heading_events, now, self.heading_steps)

    def stop_motion(self, snapshot):
        """X cancels a pending turn and anchors future motion to measured yaw."""
        yaw = root_yaw(np.r_[np.zeros(3), snapshot.quat])
        with self.lock:
            now = self.clock() - self.epoch
            current_goal = heading_at(self.initial_heading, self.heading_events, now, self.heading_steps)
            self.heading_events.append((now, 0.))
            self.heading_steps.append((now, yaw - current_goal))
            self.heading_step_enabled = False
            self.command = Command(height=self.command.height, motion_mode=self.command.motion_mode)

    def stand_at_zero(self, snapshot):
        """0 requests a standing reference; the keyboard path does no inference."""
        if self.planner_backend != 'x2':
            raise ValueError('0 standing hold requires the native X2 backend; '
                             'G1 uses --g1-idle-policy hold')
        self.stop_motion(snapshot)
        with self.lock:
            self.standing_hold_requested = True

    def standing_status(self, now):
        if (self.reference is None or not hasattr(self, 'epoch')
                or not hasattr(self.reference, 'standing_status')):
            return 'GENERATED'
        return self.reference.standing_status(now-self.epoch)

    def prepare(self, snapshot):
        """Prepare a generated reference or explicit anchor at measured heading."""
        context = self.seed_context.copy()
        yaw = root_yaw(np.r_[np.zeros(3), snapshot.quat])
        align = Rotation.from_euler("z", yaw - root_yaw(context[0]))
        origin = context[0, :3].copy(); origin[2] = 0.
        context[:, :3] = align.apply(context[:, :3] - origin)
        context[:, 3:7] = (align * Rotation.from_quat(context[:, [4, 5, 6, 3]])).as_quat()[:, [3, 0, 1, 2]]
        command = self.get_command()
        self.set_command(Command(height=command.height, motion_mode=command.motion_mode))
        fixed_anchor = getattr(self, 'standing_pose', 'reference') != 'reference'
        if getattr(self, 'pipeline', None):
            self.reference = self.pipeline.reference(context, self.get_command())
        elif fixed_anchor:
            self.reference = Reference(self.planner, context, self.get_command(), initial_pose=context[0])
        else:
            self.reference = Reference(self.planner, context, self.get_command())
        self.start_target = self.reference.qpos[0, 7:].copy()
        if fixed_anchor:
            self.start_target = standing_preparation_target(
                self.reference.qpos[0], self.standing_pose, JOINT_NAMES,
                load_gains()['standup_kp'])
        else:
            self.start_target[WRISTS] = DEFAULT_DOF[WRISTS]
        # Physical preparation poses must be attainable joint positions.
        # This check is separate from the ACTIVE policy's virtual PD targets.
        bounded = np.clip(self.start_target, self.limiter.limits[:, 0], self.limiter.limits[:, 1])
        self.start_target_clip = float(np.max(np.abs(bounded - self.start_target)))
        if self.start_target_clip > .05:
            raise ValueError("SONIC initial pose exceeds joint ranges by more than 0.05 rad")
        self.start_target = bounded
        if fixed_anchor:
            # A pose on the physical stop needs a small interior preparation
            # setpoint under gravity. Keep the original anchor as the Tracker
            # reference; this clearance only affects the preparation PD law.
            self.backend_metadata['standing_pose'].update(
                preparation_joint_corrections=[
                    dict(joint=JOINT_NAMES[i], anchor_rad=float(context[0, 7+i]),
                         preparation_rad=float(self.start_target[i]))
                    for i in np.flatnonzero(np.abs(self.start_target-context[0, 7:]) > 1e-9)])
        self.limiter.reset(self.start_target)
        # The initial reference uses zero motion; warm the available moving inputs.
        self.warmup_planner(context)
        if self.paused.is_set() or self.stop.event.is_set():
            return
        # Warm Tracker before activation. History is reset again when starting.
        self.warmup(snapshot)
        if not self.paused.is_set() and not self.stop.event.is_set():
            self.prepared.set()

    def anchor_start_heading(self, snapshot):
        """Anchor the native X2 reference to measured yaw immediately before HANDOFF.

        Preparation can take several seconds. Its IMU heading must not become
        an absolute turn request when the robot moves before Enter #2. Rotate
        the entire reference world frame once, preserving joint targets,
        pitch/roll and relative motion. Subsequent Q/E turns remain meaningful.
        G1 owns additional reference/solver state and keeps its existing path.
        """
        if self.planner_backend != 'x2':
            return None
        with self.lock:
            if self.tracking_active:
                raise RuntimeError('Startup heading cannot be re-anchored during tracking')
            if self.reference is None or self.reference.start != 0.:
                raise RuntimeError('Startup heading requires an unstarted preparation reference')
            measured_yaw = root_yaw(np.r_[np.zeros(3), snapshot.quat])
            reference_yaw = root_yaw(self.reference.qpos[0])
            delta = float(np.arctan2(np.sin(measured_yaw - reference_yaw),
                                    np.cos(measured_yaw - reference_yaw)))
            if not np.isfinite([measured_yaw, reference_yaw, delta]).all():
                raise ValueError('Startup heading must be finite')
            if abs(delta) > 1e-10:
                align = Rotation.from_euler('z', delta)
                qpos = self.reference.qpos.copy()
                origin = qpos[0, :3].copy()
                qpos[:, :3] = align.apply(qpos[:, :3] - origin) + origin
                rotations = Rotation.from_quat(qpos[:, [4, 5, 6, 3]])
                qpos[:, 3:7] = (align * rotations).as_quat()[:, [3, 0, 1, 2]]
                self.reference.qpos = qpos
            self.reference.heading.yaw = measured_yaw
            record = dict(basis='latest_measured_pelvis_yaw_at_handoff',
                          measured_yaw_deg=float(np.rad2deg(measured_yaw)),
                          previous_reference_yaw_deg=float(np.rad2deg(reference_yaw)),
                          reference_rotation_deg=float(np.rad2deg(delta)))
            self.backend_metadata['startup_heading_anchor'] = record
            return record

    def infer(self, window, snapshot, previous, timing=None):
        gravity = quat_rotate_inverse(snapshot.quat, np.array([0., 0., -1.]))
        self.history.append(gravity, snapshot.gyro,
                            (snapshot.positions - DEFAULT_DOF)[IL_TO_MJ_DOF],
                            snapshot.velocities[IL_TO_MJ_DOF], self.last_action[IL_TO_MJ_DOF])
        q = window if previous is None else np.vstack([previous, window])
        motion = {"online": {"dof": q[:, 7:], "root_trans_offset": q[:, :3],
                             "root_rot": q[:, [4, 5, 6, 3]], "fps": 50.}}
        tracker_variant = getattr(self, 'tracker_variant', 'current')
        tok = build_tokenizer_obs(
            motion, 0. if previous is None else POLICY_DT, snapshot.quat, 50.,
            future_velocity_mode=('future-grid' if tracker_variant == 'v16ft8-45000-g1'
                                  else 'source-fps'))
        proprioception = self.history.get_flat()
        if timing is not None:
            timing.mark("observation")
        output = self.actor(proprioception, tok)
        if timing is not None:
            timing.mark("onnx")
        action, target = target_from_action(output, tracker_variant=tracker_variant)
        # Keep policy action semantics in its history, matching simulation.
        self.last_action = action
        if tracker_variant == 'v16ft8-45000-g1':
            # The author's --wrist-bypass ik and --head-bypass ref alter PD
            # targets after decoding. The clipped policy action, including
            # wrists and head, still enters the next observation history.
            # Wrist yaw remains controlled by the policy.
            target[WRIST_PITCH_ROLL_INDICES] = vector(
                window[0, 7 + np.asarray(WRIST_PITCH_ROLL_INDICES)],
                4, 'reference wrist target')
            target[29:31] = vector(window[0, 7+29:7+31], 2, 'reference head target')
        target = apply_zombie_wrist_reference(
            target, window[0], enabled=getattr(self, 'zombie_wrist_reference', False))
        target = self.limiter.apply(target)
        if timing is not None:
            timing.mark("target")
        return target

    def _thread(self, function, *args):
        def guarded():
            try:
                function(*args)
            except Exception as exc:
                if not self.paused.is_set():
                    self.stop.request(f"{function.__name__}: {exc}")
        thread = threading.Thread(target=guarded, daemon=True, name=function.__name__)
        self.threads.append(thread)
        thread.start()

    def prepare_async(self, snapshot):
        if not self.begin_preparation():
            return False
        self._thread(self.prepare, snapshot)
        return True

    def start(self, sensors):
        if not self._reset_tracking(time.monotonic()):
            return False
        self._thread(self._planning)
        self._thread(self._tracking, sensors)
        return True

    def _reset_tracking(self, now):
        """Initialize shared tracking state in the transport's time domain."""
        if self.paused.is_set():
            return False
        if not self.prepared.is_set() or self.stop.event.is_set():
            raise RuntimeError("Runtime is not prepared")
        self.history.reset()
        self.last_action[:] = 0.
        self.limiter.reset(self.start_target)
        self.epoch = now
        self.tracking_active = True
        with self.lock:
            # Activation always tracks the prepared zero-speed start reference.
            self.command = Command(height=self.command.height, motion_mode=self.command.motion_mode)
            self.standing_hold_requested = False
            if self.planner_backend == 'x2' and hasattr(self.reference, 'configure_standing_hold'):
                pose = self.reference.qpos[0].copy()
                if getattr(self, 'standing_pose', 'reference') == 'reference':
                    pose[7:] = self.start_target
                self.reference.configure_standing_hold(
                    pose, self.command, blend_seconds=self.zero_speed_blend_seconds,
                    initial_hold=self.zero_speed_policy == 'hold')
            self.initial_heading = self.reference.heading.yaw
            self.heading_events = [(0., self.command.yaw_rate)]
            self.heading_steps = []
            self.heading_step_enabled = False
            self.plans.clear()
            self.plans.append((0., self.reference.qpos.copy()))
            self.output = (self.epoch, self.start_target.copy())
        return True

    def _planning(self):
        while not self.stop.event.is_set() and not self.paused.is_set():
            boundary = self.reference.next_update
            deadline = self.epoch + boundary
            scheduled = deadline - self.planner_lead_seconds
            if self.paused.wait(max(0., scheduled - time.monotonic())) or self.stop.event.is_set():
                return
            started = time.monotonic()
            record = {"boundary": boundary, "scheduled": scheduled, "started": started,
                      "wakeup_delay_seconds": max(0., started - scheduled),
                      "command": None, "outcome": "error"}
            self._last_process_handoff = None
            delivered = None
            delivery_checked_at = None
            predictions, first_prediction = [], 0
            try:
                self.planner_progress("computing", record)
                if started >= deadline:
                    raise RuntimeError("Planner woke after replan deadline")
                predictions = getattr(getattr(self, "planner", None), "calls", [])
                first_prediction = len(predictions)
                command = self.update_reference(boundary)
                computed = time.monotonic()
                record.update(command=command.__dict__, compute_seconds=computed - started)
                if self.paused.is_set() or self.stop.event.is_set():
                    record["outcome"] = "cancelled"
                    return
                if computed > deadline:
                    raise RuntimeError(
                        f"Planner missed replan deadline: compute={(computed-started)*1000:.1f} ms, "
                        f"available={(deadline-started)*1000:.1f} ms"
                    )
                # Best-effort progress/diagnostic copies must not consume the
                # final delivery margin. The process transport checks the
                # original deadline immediately before committing its sequence.
                try:
                    publication = self._publish_reference()
                finally:
                    returned_at = time.monotonic()
                    record["publication_seconds"] = returned_at - computed
                if publication is None:  # Existing in-process/simulation path.
                    delivered = returned_at
                else:
                    delivered = publication['checked_at']
                    record['publication_detail'] = dict(publication, returned_at=returned_at)
                    record['delivery_checked_at'] = delivered
                delivery_checked_at = delivered
                if delivered > deadline:
                    raise RuntimeError(
                        f"Planner missed IPC delivery deadline: publication={(delivered-computed)*1000:.1f} ms, "
                        f"late={(delivered-deadline)*1000:.1f} ms"
                    )
                record["outcome"] = "published"
            except Exception as exc:
                record["error"] = str(exc)
                if hasattr(exc, 'publication_detail'):
                    record['publication_detail'] = dict(exc.publication_detail,
                                                        returned_at=time.monotonic())
                    delivery_checked_at = exc.publication_detail['checked_at']
                    record['delivery_checked_at'] = delivery_checked_at
                raise
            finally:
                record["predictions"] = [dict(row) for row in predictions[first_prediction:]]
                finished = time.monotonic()
                record.update(finished=finished, wall_seconds=finished-started,
                              deadline_margin_seconds=deadline-(delivery_checked_at
                                  if delivery_checked_at is not None else finished))
                if delivered is not None:
                    record['post_delivery_seconds'] = finished-delivered
                handoff = getattr(self, '_last_process_handoff', None)
                if handoff is not None and handoff['boundary'] == boundary:
                    record['process_handoff'] = dict(handoff)
                with self._timing_lock:
                    self.planner_cycle_count += 1
                    self._planner_cycles.append(record)
                self.planner_progress(record["outcome"], record)

    def _publish_reference(self):
        with self.lock:
            self.plans.append((self.reference.start, self.reference.qpos.copy()))

    def planning_command(self, boundary):
        """Snapshot a command and heading for synchronous or process planning."""
        with self.lock:
            command = self.command
            events, steps = tuple(self.heading_events), tuple(self.heading_steps)
            turn_enabled = self.heading_step_enabled
        goal = heading_at(self.initial_heading, events, boundary, steps)
        if self.planner_backend == 'x2' and turn_enabled and command.mode == 0:
            # Native HeadingTarget corrects against the last context frame.
            context_pose = self.reference_sampler(self.reference.qpos).sample(
                np.array([boundary - self.reference.start + 3/30]))[0]
            error = float(np.arctan2(np.sin(goal - root_yaw(context_pose)),
                                    np.cos(goal - root_yaw(context_pose))))
            if abs(error) > np.deg2rad(2.):
                command = replace(command, mode_override=command.motion_mode)
        return command, goal

    def update_reference(self, boundary):
        """Shared live/simulation heading planning, including discrete turns."""
        command, goal = self.planning_command(boundary)
        self.compute_reference(boundary, command, goal)
        return command

    def compute_reference(self, boundary, command, goal):
        """Compute on the planner thread or its child; never on the policy tick.

        Child results must preserve their requested boundary. A deadline, pause
        or stop never installs a late result. The existing planner loop still
        checks the subsequent Tracker IPC publication against the same deadline.
        """
        if self.g1_planner_worker == 'process':
            from concurrent.futures import TimeoutError
            source_start = self.reference.start
            active = self.tracking_active
            deadline = self.epoch + boundary if active else None
            submitted = time.monotonic()
            handoff = self._last_process_handoff = dict(
                boundary=boundary, deadline=deadline, submit_started_at=submitted,
                outcome='submitting')
            if deadline is not None and submitted >= deadline:
                handoff['outcome'] = 'submission_late'
                raise RuntimeError('Planner submission missed replan deadline')
            try:
                future = self.pipeline.submit_plan(self.reference, boundary, command, goal)
            except Exception:
                handoff['outcome'] = 'submission_error'
                raise
            handoff['submit_returned_at'] = time.monotonic()
            # Submission is part of the same absolute delivery budget; it must
            # not extend the wait beyond the original reference boundary.
            remaining = 30. if deadline is None else deadline - handoff['submit_returned_at']
            if remaining <= 0:
                handoff['outcome'] = 'submission_late'
                raise RuntimeError('Planner submission missed replan deadline')
            try:
                try:
                    result = future.result(timeout=remaining)
                finally:
                    handoff['parent_resumed_at'] = time.monotonic()
            except TimeoutError as exc:
                handoff['outcome'] = 'wait_timeout'
                raise RuntimeError(f'Planner process missed replan deadline at {boundary:.6f}s') from exc
            except Exception:
                handoff['outcome'] = 'worker_error'
                raise
            handoff.update({key: result[key] for key in (
                'submitted_at', 'worker_started_at', 'worker_finished_at',
                'received_at', 'future_ready_at') if key in result})
            self.pipeline.record(result)
            if self.stop.event.is_set() or self.paused.is_set():
                handoff['outcome'] = 'cancelled'
                raise RuntimeError('Planner result cancelled before installation')
            if (not np.isfinite([result['start'], result['next_update'], result['received_at']]).all()
                    or abs(result['start'] - boundary) > 1e-8
                    or abs(result['next_update'] - boundary - self.replan_seconds) > 1e-8
                    or self.reference.start != source_start):
                handoff['outcome'] = 'invalid_boundary'
                raise RuntimeError('Planner returned the wrong reference boundary')
            handoff['checked_at'] = time.monotonic()
            if deadline is not None and (handoff['checked_at'] > deadline or result['received_at'] > deadline):
                handoff['outcome'] = 'delivery_late'
                raise RuntimeError('Planner process missed replan delivery deadline: '
                    f"receipt_late={max(0., result['received_at']-deadline)*1000:.1f} ms, "
                    f"parent_check_late={max(0., handoff['checked_at']-deadline)*1000:.1f} ms")
            self.reference.install(result)
            handoff.update(installed_at=time.monotonic(), outcome='installed')
            return
        self.reference.heading.yaw = goal
        self.reference.heading.time = boundary
        self.reference.heading.previous_rate = command.yaw_rate
        if getattr(self.reference, '_standing_pose', None) is not None:
            with self.lock:
                standing = self.zero_speed_policy == 'hold' or self.standing_hold_requested
            self.reference.update(boundary, command, standing_hold=standing)
        else:
            self.reference.update(boundary, command)

    def reference_window(self, now):
        with self.lock:
            eligible = [(s, q) for s, q in self.plans if s <= now + 1e-9]
        if not eligible:
            raise RuntimeError("No reference covering current time")
        start, qpos = eligible[-1]
        return self.reference_sampler(qpos).sample(now - start + np.arange(46) * POLICY_DT)

    def reference_sampler(self, qpos):
        # Only immutable committed snapshots enter this cache. Keep the source
        # object, rather than just id(), so recycled ids cannot match a new plan.
        if not hasattr(self, "_reference_samplers"):
            self._reference_samplers = deque(maxlen=3)
        for source, sampler in self._reference_samplers:
            if source is qpos and sampler.fps == self.reference_fps:
                return sampler
        sampler = ReferenceSampler(qpos, fps=self.reference_fps)
        self._reference_samplers.append((qpos, sampler))
        return sampler

    def previous_reference_pose(self, now):
        """Exact t-20ms, not the preceding wall-clock iteration's pose."""
        previous_time = now - POLICY_DT
        if previous_time < 0:
            return None
        with self.lock:
            eligible = [(s, q) for s, q in self.plans if s <= previous_time + 1e-9]
        if not eligible:
            raise RuntimeError("No reference covering previous sample")
        start, qpos = eligible[-1]
        return self.reference_sampler(qpos).sample(np.array([previous_time - start]))[0]

    def _tracking(self, sensors):
        # Also support small ROS-free test runtimes constructed with __new__.
        if not hasattr(self, "_timing_lock"):
            self._init_timing_diagnostics()
        if not hasattr(self, "tracker_timings"):
            self.tracker_timings = []
        due = self.epoch
        while not self.stop.event.is_set() and not self.paused.is_set():
            if self.paused.wait(max(0., due - time.monotonic())) or self.stop.event.is_set():
                return
            now = time.monotonic()
            cpu_start = time.thread_time()
            timing = TrackerCycleTiming(now, cpu_start)
            scheduled = due
            with self._timing_lock:
                self.tracker_cycle_count += 1
            try:
                due = next_tracker_due(now, due)
                window = self.reference_window(now - self.epoch)
                previous = self.previous_reference_pose(now - self.epoch)
                timing.mark("reference")
                # Reference IPC decode/resampling needs no robot state. Do it
                # before acquiring state so that this work cannot age the
                # feedback supplied to the policy. Keep the whole cycle's
                # original deadline and conservative output timestamp.
                acquired_at = time.monotonic()
                snapshot = sensors.snapshot(acquired_at, self.sensor_timeout)
                timing.sensor_acquired_at = time.monotonic()
                timing.sensor_oldest_receipt_at = float(snapshot.oldest)
                timing.sensor_ipc_written_at = snapshot.ipc_written_at
                timing.joint_receipt_at = snapshot.joint_receipt_at
                timing.imu_receipt_at = snapshot.imu_receipt_at
                if getattr(self, 'record_inference_inputs', False):
                    # These arrays belong to this acquired snapshot. Conversion
                    # to a shutdown-only JSON record happens after output commit.
                    timing.inference_snapshot = snapshot
                    timing.reference_pose = window[0].copy()
                timing.mark("snapshot")
                target = self.infer(window, snapshot, previous, timing=timing)
                with self.output_guard():
                    # Include output-lock waiting in the same 20 ms budget.
                    finished, cpu_finished = timing.mark("output_lock")
                    if self.paused.is_set() or self.stop.event.is_set():
                        outcome = "cancelled"
                    elif finished - now > POLICY_DT:
                        outcome = "overrun"
                    else:
                        outcome = "published"
                        # Keep cycle acquisition time, never delayed completion.
                        accepted = self.accept_output(now, target, timing=timing)
                        if accepted is not None:
                            # Process output staging also checks cancellation
                            # and the deadline immediately before commit.
                            finished, cpu_finished = timing.mark('output_commit')
                            if accepted is False:
                                outcome = 'cancelled'
            except Exception:
                self._record_tracker_cycle(timing, scheduled, "error",
                                           time.monotonic(), time.thread_time())
                raise
            record = self._record_tracker_cycle(timing, scheduled, outcome, finished, cpu_finished)
            if outcome == "cancelled":
                return
            if outcome == "overrun":
                phases = ", ".join(
                    f"{name}={part['wall_seconds']*1000:.1f}/{part['cpu_seconds']*1000:.1f}"
                    for name, part in record["phases"].items()
                )
                external = record["overlapping_external_timings"]
                raise RuntimeError(
                    f"Tracker cycle exceeded 20 ms: cycle={record['cycle']}, "
                    f"successful_outputs={record['successful_outputs']}, "
                    f"wall={record['wall_seconds']*1000:.1f} ms, "
                    f"thread CPU={record['cpu_seconds']*1000:.1f} ms, "
                    f"wakeup_delay={record['wakeup_delay_seconds']*1000:.1f} ms; "
                    f"phases wall/CPU ms: {phases}; overlapping_external_timings={external}; "
                    f"reference_detail={record['reference_detail']}"
                )

    def latest(self):
        self.poll()
        with self.lock:
            if self.output is None:
                raise RuntimeError("No tracker output")
            return self.output[0], self.output[1].copy()

    def close(self):
        self.stop.request("runtime closed")
        self.paused.set()
        for thread in self.threads:
            thread.join(timeout=.1)
        if self.g1_planner_worker == 'process':
            # Only shutdown may wait for the child. Retain its last diagnostic
            # packet if it finishes after stop; no result can be published then.
            self.pipeline.close(grace_seconds=2.)
            for thread in self.threads:
                thread.join(timeout=.1)
