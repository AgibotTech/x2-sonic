"""SONIC G1 Planner adapter for the existing X2 reference player.

The public API intentionally matches :mod:`sonic_x2_planner`: ``Command``,
``Planner``, ``Reference`` and ``root_yaw``.  The only extra stage is a local
G1-to-X2 kinematic retarget after every G1 Planner horizon.  Both the G1 and
X2 references retain the same absolute simulation-time origin and use the
same four-frame replan cross-fade as the native X2 planner runtime.
An optional ReferencePostprocessor runs after blending/resampling and commits
a 50 Hz X2 horizon with incoming velocity preserved across replans. Without
it, the existing kinematic player's 30 Hz reference behavior is retained.
Optional joint offsets apply once to each fresh IK result before this blend.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
import math
from pathlib import Path
import time

import numpy as np
import onnxruntime as ort
from scipy.spatial.transform import Rotation, Slerp

from sonic_planner_probe import make_inputs
from sonic_reference_constraints import ReferencePostprocessor
from sonic_x2_planner import Command, root_yaw
from sonic_x2_policy import MUJOCO_JOINT_NAMES
from x2_retarget import G1_XML, X2_URDF, X2_XML, Retargeter, Settings, resample


RAW_FPS = 30.0
REPLAN_SECONDS = 16 / RAW_FPS
BLEND_FRAMES = 4
WINDOW_SECONDS = 45 / 50
ZOMBIE_ARM_PROFILES = ('original', 'reach', 'wrist-only')
ZOMBIE_BACKWARD_POLICIES = ('mode24', 'reach-walk')
ZOMBIE_MOTION_POLICIES = ('legacy', 'reach-walk', 'reach-directional-walk')
# Retain the installed reach profile as the default for optional A/B testing.
ZOMBIE_RIGHT_ELBOW_FLEXION_SCALE = .65
ZOMBIE_RIGHT_SHOULDER_FORWARD_RAD = .25
# Established inward left-palm correction in reach and wrist-only profiles.
ZOMBIE_LEFT_WRIST_YAW_RAD = -2.45 + math.pi / 2
ZOMBIE_LEFT_WRIST_PITCH_RAD = 0.5
ZOMBIE_LEFT_SHOULDER_CLEARANCE_RAD = 0.07
ZOMBIE_LEFT_SHOULDER_LOWER_RAD = 0.10
ZOMBIE_WAIST_BACKWARD_RAD = 0
ZOMBIE_WAIST_EXTRA_BACKWARD_RAD = 0
ZOMBIE_TORSO_LEVEL_BLEND = 0.5
ZOMBIE_TORSO_FORWARD_LIMIT_RAD = 0.10
# Opt-in retreat keeps a forward-reach arm pose while the legs use WALK.
# Mean of the unchanged reach reference at 3..5 s, vx=.2, seed=1234;
# provenance: artifacts/reach_backward_20261104/forward_reach_template/.
# MJCF arm order: left shoulder through wrist, then right shoulder through wrist.
ZOMBIE_REACH_BACKWARD_ARMS = (
    -0.46074619547993606, 0.012000001966953276, -0.7011818505727844,
    -1.1561363116216905, ZOMBIE_LEFT_WRIST_YAW_RAD, ZOMBIE_LEFT_WRIST_PITCH_RAD, 0.,
    -0.9891868720610139, 0.05792656343430281, 0.8872638295135421,
    -0.9078751096481102, 0., 0., 0.,
)
# At .1 m/s the current Tracker still steps in place with WALK + reach arms.
# This is a planner conditioning floor, not a promise about measured speed.
ZOMBIE_REACH_BACKWARD_MIN_SPEED = .18
# Opt-in bidirectional reach walking. Retain the tested retreat posture and
# trim the forward trunk bias only while advancing.
ZOMBIE_REACH_FORWARD_WAIST_RAD = .08


def _native_thread_ids():
    """Identify session-owned workers without changing scheduling or affinity."""
    try:
        return {int(path.name) for path in Path('/proc/self/task').iterdir()}
    except (OSError, ValueError):
        return None


def _validate_qpos(sequence: np.ndarray, width: int) -> np.ndarray:
    qpos = np.asarray(sequence, dtype=np.float64)
    if qpos.ndim != 2 or qpos.shape[1] != width or len(qpos) < 2:
        raise ValueError(f"expected qpos shape (N>=2, {width}), got {qpos.shape}")
    if not np.isfinite(qpos).all():
        raise ValueError("qpos contains NaN or Inf")
    norms = np.linalg.norm(qpos[:, 3:7], axis=1)
    if np.max(np.abs(norms - 1.0)) > 1e-3:
        raise ValueError("root quaternions must be unit wxyz quaternions")
    return qpos


def sample(sequence: np.ndarray, times: np.ndarray, fps: float = RAW_FPS) -> np.ndarray:
    """Sample a strict qpos horizon with linear joints and root quaternion SLERP."""
    qpos = _validate_qpos(sequence, np.asarray(sequence).shape[1])
    query = np.asarray(times, dtype=np.float64)
    duration = (len(qpos) - 1) / fps
    if not np.isfinite(query).all() or np.any(query < -1e-8) or np.any(query > duration + 1e-8):
        raise ValueError("reference horizon exhausted")
    query = np.clip(query, 0.0, duration)
    frames = query * fps
    low = np.floor(frames).astype(int)
    high = np.minimum(low + 1, len(qpos) - 1)
    amount = (frames - low)[..., None]
    result = (1.0 - amount) * qpos[low] + amount * qpos[high]
    rotations = Rotation.from_quat(qpos[:, [4, 5, 6, 3]])
    interpolated = Slerp(np.arange(len(qpos)) / fps, rotations)(query.reshape(-1))
    result[..., 3:7] = interpolated.as_quat()[:, [3, 0, 1, 2]].reshape(query.shape + (4,))
    return result.astype(np.float32)


def blend(old: np.ndarray, new: np.ndarray, count: int = BLEND_FRAMES) -> np.ndarray:
    """Use the native X2 planner's four-frame, shortest-arc cross-fade."""
    old = _validate_qpos(old, np.asarray(old).shape[1])
    new = _validate_qpos(new, np.asarray(new).shape[1])
    if old.shape[1] != new.shape[1]:
        raise ValueError("cannot blend qpos horizons with different widths")
    result = np.array(new, dtype=np.float32, copy=True)
    frame_count = min(count + 1, len(old), len(new))
    for frame in range(frame_count):
        amount = frame / count
        result[frame] = (1.0 - amount) * old[frame] + amount * new[frame]
        pair = Rotation.from_quat(
            np.asarray([old[frame], new[frame]])[:, [4, 5, 6, 3]]
        )
        result[frame, 3:7] = Slerp([0.0, 1.0], pair)([amount]).as_quat()[
            0, [3, 0, 1, 2]
        ]
    for frame in range(1, len(result)):
        if np.dot(result[frame - 1, 3:7], result[frame, 3:7]) < 0.0:
            result[frame, 3:7] *= -1.0
    return result


def _wrap_angle(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


def _qpos_yaw(qpos: np.ndarray) -> float:
    w, x, y, z = np.asarray(qpos)[3:7]
    return float(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


@dataclass(frozen=True)
class G1Intent:
    """Absolute directions required by the official G1 Planner."""

    command: Command
    facing_yaw: float
    backward_policy: str = 'mode24'
    motion_policy: str = 'legacy'
    backward_speed_scale: float = 1.0
    lateral_walk_active: bool | None = None

    @property
    def reach_lateral(self) -> bool:
        if self.motion_policy != 'reach-directional-walk' or self.command.motion_mode != 24:
            return False
        if self.lateral_walk_active is not None:
            return self.lateral_walk_active
        if self.command.vx <= 1e-3:
            return abs(self.command.vy) > 1e-3
        return abs(self.command.vy) > max(.04, .2 * max(self.command.vx, 0.))

    @property
    def reach_motion(self) -> bool:
        return (self.motion_policy == 'reach-walk' and self.command.motion_mode == 24
                and abs(self.command.vx) > 1e-3)

    @property
    def reach_backward(self) -> bool:
        return ((self.backward_policy == 'reach-walk' or self.reach_motion
                 or self.motion_policy == 'reach-directional-walk')
                and self.command.motion_mode == 24 and self.command.vx < -1e-3)

    @property
    def reach_walk(self) -> bool:
        return self.reach_backward or self.reach_motion or self.reach_lateral

    @property
    def speed(self) -> float:
        return float(math.hypot(self.command.vx, self.command.vy))

    @property
    def moving(self) -> bool:
        return self.speed > 1e-6

    @property
    def mode(self) -> int:
        # The released planner uses IDLE plus a changing facing vector for an
        # in-place turn.  WALK/RUN modes are reserved for translation.
        if not self.moving:
            return 0
        if self.reach_walk:
            return 1
        # Translation direction is carried by movement_direction, including
        # retreat. Keep the selected gait for every direction of translation.
        return self.command.motion_mode

    @property
    def target_velocity(self) -> float:
        if self.reach_backward:
            return max(self.speed * self.backward_speed_scale, ZOMBIE_REACH_BACKWARD_MIN_SPEED)
        if self.reach_motion:
            return max(self.speed, ZOMBIE_REACH_BACKWARD_MIN_SPEED)
        return self.speed if self.moving else -1.0

    def facing_direction(self) -> np.ndarray:
        return np.asarray(
            [[math.cos(self.facing_yaw), math.sin(self.facing_yaw), 0.0]],
            dtype=np.float32,
        )

    def movement_direction(self) -> np.ndarray:
        if not self.moving:
            return np.zeros((1, 3), dtype=np.float32)
        direction = self.facing_yaw + math.atan2(self.command.vy, self.command.vx)
        return np.asarray(
            [[math.cos(direction), math.sin(direction), 0.0]], dtype=np.float32
        )


class FacingTarget:
    """World heading setpoint with discrete shifts and optional yaw-rate input."""

    def __init__(self, initial_yaw: float, command: Command, gain: float = 1.0):
        command.intent()
        if not np.isfinite([initial_yaw, gain]).all() or gain < 0.0:
            raise ValueError("heading and nonnegative gain must be finite")
        self.yaw = float(initial_yaw)
        self.gain = float(gain)
        self.time = 0.0
        self.previous_rate = float(command.yaw_rate)

    def advance(self, now: float, command: Command) -> None:
        command.intent()
        if not np.isfinite(now) or now < self.time - 1e-10:
            raise ValueError("facing target requires monotonic finite simulation time")
        self.yaw += self.previous_rate * max(0.0, now - self.time)
        self.time = float(now)
        self.previous_rate = float(command.yaw_rate)

    def shift(self, delta: float) -> None:
        if not np.isfinite(delta):
            raise ValueError("heading shift must be finite")
        self.yaw = _wrap_angle(self.yaw + float(delta))

    def intent(self, context: np.ndarray, command: Command) -> tuple[G1Intent, float]:
        desired = self.yaw + command.yaw_rate * (3 / RAW_FPS)
        context_yaw = _qpos_yaw(context[-1])
        error = _wrap_angle(desired - context_yaw)
        facing = context_yaw + self.gain * error
        return G1Intent(command, _wrap_angle(facing)), error


def validate_planner_contract(session: ort.InferenceSession) -> None:
    expected_inputs = {
        "context_mujoco_qpos": [1, 4, 36],
        "target_vel": [1],
        "mode": [1],
        "movement_direction": [1, 3],
        "facing_direction": [1, 3],
        "random_seed": [1],
        "has_specific_target": [1, 1],
        "specific_target_positions": [1, 4, 3],
        "specific_target_headings": [1, 4],
        "allowed_pred_num_tokens": [1, 11],
        "height": [1],
    }
    expected_outputs = {
        "mujoco_qpos": [1, 64, 36],
        "num_pred_frames": [1],
    }
    actual_inputs = {item.name: item.shape for item in session.get_inputs()}
    actual_outputs = {item.name: item.shape for item in session.get_outputs()}
    if actual_inputs != expected_inputs or actual_outputs != expected_outputs:
        raise ValueError(
            f"unexpected G1 Planner ONNX contract: inputs={actual_inputs}, "
            f"outputs={actual_outputs}"
        )


class Planner:
    """Official G1 Planner followed synchronously by the local X2 retargeter."""

    def __init__(
        self,
        model: Path,
        seed: int = 1234,
        *,
        pose: str = "deploy_default",
        max_tokens: int = 16,
        horizon_policy: str = "natural",
        onnx_threads: int = 4,
        execution_provider: str = 'cpu',
        retarget_fps: int = 15,
        max_nfev: int = 10,
        g1_xml: Path = G1_XML,
        x2_xml: Path = X2_XML,
        x2_urdf: Path = X2_URDF,
        retargeter: Retargeter | None = None,
    ):
        if horizon_policy not in ("natural", "minimum"):
            raise ValueError("horizon_policy must be natural or minimum")
        if not isinstance(onnx_threads, int) or isinstance(onnx_threads, bool) or onnx_threads < 1:
            raise ValueError("onnx_threads must be a positive integer")
        if not 6 <= max_tokens <= 16:
            raise ValueError("max_tokens must be in [6, 16]")
        if not isinstance(retarget_fps, int) or not 1 <= retarget_fps <= RAW_FPS:
            raise ValueError("retarget_fps must be an integer in [1, 30]")
        if not isinstance(max_nfev, int) or max_nfev < 1:
            raise ValueError("max_nfev must be a positive integer")
        options = ort.SessionOptions()
        options.intra_op_num_threads = onnx_threads
        options.inter_op_num_threads = 1
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        options.add_session_config_entry("session.inter_op.allow_spinning", "0")
        threads_before = _native_thread_ids()
        if execution_provider not in ('cpu', 'cuda'):
            raise ValueError('G1 planner provider must be cpu or cuda')
        providers = ['CPUExecutionProvider']
        if execution_provider == 'cuda':
            if 'CUDAExecutionProvider' not in ort.get_available_providers():
                raise RuntimeError('CUDA G1 planner requested, but CUDA EP is unavailable')
            # Jetson shares RAM between CPU and CUDA. Avoid power-of-two arena
            # growth and retained CPU packing/workspace copies of this large model.
            options.enable_cpu_mem_arena = False
            options.add_session_config_entry('session.disable_prepacking', '1')
            providers = [('CUDAExecutionProvider', {
                'use_tf32': '0',
                'arena_extend_strategy': 'kSameAsRequested',
                'gpu_mem_limit': str(2 * 1024**3),
                'cudnn_conv_use_max_workspace': '0',
            }), 'CPUExecutionProvider']
        self.session = ort.InferenceSession(str(model), options, providers=providers)
        self.runtime_config = dict(
            requested_provider=execution_provider,
            active_providers=self.session.get_providers(),
            provider_options=self.session.get_provider_options(),
            cpu_mem_arena=options.enable_cpu_mem_arena,
            graph_optimization=str(options.graph_optimization_level),
            disable_prepacking=execution_provider == 'cuda',
        )
        if execution_provider == 'cuda':
            if self.session.get_providers()[0] != 'CUDAExecutionProvider':
                raise RuntimeError('CUDA G1 planner initialization failed; CPU fallback refused')
            self.session.disable_fallback()
        threads_after = _native_thread_ids()
        self.onnx_worker_thread_ids = (
            tuple(sorted(threads_after - threads_before))
            if threads_before is not None and threads_after is not None else None
        )
        validate_planner_contract(self.session)
        self.seed = int(seed)
        self.pose = pose
        self.max_tokens = int(max_tokens)
        self.horizon_policy = horizon_policy
        self.onnx_threads = onnx_threads
        self.retarget_fps = int(retarget_fps)
        # Injectable solver: implement the existing solve(qpos, dt) contract.
        self.engine = retargeter if retargeter is not None else Retargeter(
            g1_xml, x2_xml, x2_urdf, Settings(max_nfev=int(max_nfev))
        )
        if list(self.engine.dst.joint_names) != MUJOCO_JOINT_NAMES:
            raise ValueError("retarget X2 joint order differs from tracker MJCF order")
        self.initial_g1_context = make_inputs(
            self.session, -1.0, 0, self.seed, self.pose
        )["context_mujoco_qpos"][0].copy()
        self.calls: list[dict] = []
        self.retargets: list[dict] = []

    def context_with_x2_standing_arms(self, context: np.ndarray, x2_pose: np.ndarray) -> np.ndarray:
        """Match X2 upper-arm and forearm directions in the G1 torso frame."""
        from scipy.optimize import least_squares

        src, dst = self.engine.src, self.engine.dst
        result = context.copy()
        pose = result[0].astype(np.float64, copy=True)
        dst.set(x2_pose)

        def arm_directions(robot, side, wrist):
            p = robot.data.xpos
            torso = robot.data.xmat[robot.body('torso_link')].reshape(3, 3)
            shoulder = p[robot.body(side + '_shoulder_pitch_link')]
            elbow = p[robot.body(side + '_elbow_link')]
            hand = p[robot.body(wrist)]
            segments = np.stack((elbow - shoulder, hand - elbow))
            return (segments / np.linalg.norm(segments, axis=1, keepdims=True)) @ torso

        for side, src_wrist, dst_wrist in zip(
                ('left', 'right'), self.engine.source_wrists, self.engine.target_wrists):
            target = arm_directions(dst, side, dst_wrist)
            joints = [src.joint_names.index(f'{side}_{name}_joint') for name in
                      ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow')]
            indices = src.qadr[joints]
            bounds = src.limits[joints].T
            start = np.clip(pose[indices], *bounds)

            def error(angles):
                pose[indices] = angles
                src.set(pose)
                return np.r_[(arm_directions(src, side, src_wrist) - target).ravel(),
                             .005 * (angles - start)]

            fit = least_squares(error, start, bounds=bounds, max_nfev=20)
            pose[indices] = fit.x
            result[:, indices] = fit.x
        return result

    def predict(self, context: np.ndarray, intent: G1Intent, *, min_tokens: int = 6) -> np.ndarray:
        if not isinstance(min_tokens, int) or not 6 <= min_tokens <= self.max_tokens:
            raise ValueError("min_tokens must be an integer in [6, max_tokens]")
        context = _validate_qpos(context, 36)
        if context.shape != (4, 36):
            raise ValueError("G1 Planner needs four 30 Hz context frames")
        values = make_inputs(
            self.session,
            intent.target_velocity,
            intent.mode,
            self.seed,
            self.pose,
        )
        values["context_mujoco_qpos"] = context[None].astype(np.float32)
        values["movement_direction"] = intent.movement_direction()
        values["facing_direction"] = intent.facing_direction()
        # Token mask indices 0..10 select 6..16 tokens, four valid frames each.
        values["allowed_pred_num_tokens"][:, : min_tokens - 6] = 0
        values["allowed_pred_num_tokens"][:, self.max_tokens - 6 + 1 :] = 0
        start = time.perf_counter()
        predicted, valid_frames = self.session.run(
            ["mujoco_qpos", "num_pred_frames"], values
        )
        elapsed = time.perf_counter() - start
        count = int(np.asarray(valid_frames).reshape(-1)[0])
        if predicted.shape != (1, 64, 36) or not 4 < count <= 64:
            raise RuntimeError(
                f"invalid G1 Planner output shape/count: {predicted.shape}, {count}"
            )
        if count % 4 or not min_tokens * 4 <= count <= self.max_tokens * 4:
            raise RuntimeError(
                f"G1 Planner output violates token mask: {count} valid frames, "
                f"allowed tokens [{min_tokens}, {self.max_tokens}]"
            )
        result = _validate_qpos(predicted[0, :count], 36).astype(np.float32)
        self.calls.append(
            {
                "seconds": elapsed,
                "valid_frames": count,
                "min_tokens": min_tokens,
                "max_tokens": self.max_tokens,
                "command": asdict(intent.command),
                "mode": intent.mode,
                "facing_yaw": intent.facing_yaw,
                "target_velocity": intent.target_velocity,
                "zombie_backward_policy": intent.backward_policy,
                "zombie_motion_policy": intent.motion_policy,
                "zombie_backward_speed_scale": intent.backward_speed_scale,
                "zombie_lateral_walk_active": intent.reach_lateral,
            }
        )
        return result

    def horizon(self, context: np.ndarray, intent: G1Intent) -> np.ndarray:
        # Leave room for the tail dropped by retarget-rate resampling too.
        required = REPLAN_SECONDS + WINDOW_SECONDS + 0.04 + 1 / self.retarget_fps
        required_frames = math.ceil(required * RAW_FPS) + 1
        # Ask for enough valid frames on the first run instead of accepting a
        # short segment and paying for a second full ONNX call to extend it.
        # Respect explicit small max_tokens and low IK rates: when one model
        # output cannot cover the horizon, retain bounded continuation below.
        # Length also conditions the learned motion. Keep the original policy
        # by default: forcing longer segments can reduce locomotion speed.
        min_tokens = (min(self.max_tokens, max(6, math.ceil(required_frames / 4)))
                      if self.horizon_policy == "minimum" else 6)
        result = self.predict(context, intent, min_tokens=min_tokens)
        for _ in range(6):
            if (len(result) - 1) / RAW_FPS >= required:
                return result
            start = len(result) - 4
            continuation = self.predict(result[start : start + 4], intent)
            continuation = blend(result[start:], continuation)
            result = np.concatenate([result[:start], continuation])
        raise RuntimeError("could not generate a sufficiently long G1 Planner horizon")

    def retarget(self, g1_qpos: np.ndarray) -> tuple[np.ndarray, np.ndarray, dict]:
        """Retarget one horizon and return aligned 30 Hz G1/X2 references."""
        g1_qpos = _validate_qpos(g1_qpos, 36)
        # Autoregressive continuation can overshoot by almost a full horizon.
        # Bound IK work to the next replan + tracker preview + recovery reserve;
        # frames beyond that will be replanned before the tracker consumes them.
        duration_budget = REPLAN_SECONDS + WINDOW_SECONDS + 0.5 + 1 / self.retarget_fps
        g1_qpos = g1_qpos[:int(math.ceil(duration_budget * RAW_FPS)) + 1]
        source, _ = resample(g1_qpos, RAW_FPS, self.retarget_fps)
        start = time.perf_counter()
        arrays, report = self.engine.solve(source, 1.0 / self.retarget_fps)
        elapsed = time.perf_counter() - start
        duration = (len(arrays["qpos"]) - 1) / self.retarget_fps
        count = int(math.floor(duration * RAW_FPS + 1e-8)) + 1
        times = np.arange(count) / RAW_FPS
        aligned_g1 = sample(g1_qpos, times, RAW_FPS)
        aligned_x2 = sample(_validate_qpos(arrays["qpos"], 38), times, self.retarget_fps)
        record = {
            "seconds": elapsed,
            "frames": len(aligned_x2),
            "failures": tuple(report["kinematic_failures"]),
        }
        if 'ik_solver' in report:
            solves = report['solver_frame_results']
            record.update(solver=report['ik_solver'], ik_frames=len(solves),
                          function_evaluations=sum(row['nfev'] for row in solves),
                          trf_fallback_frames=sum(row.get('fallback_reason') is not None for row in solves))
        # Keep contact evidence alongside timing; injected solvers may omit it.
        record.update({key: report[key] for key in (
            "contact_model", "support_contact_fraction", "support_slip_max_m",
            "support_slip_point", "source_grounded_fast_fraction") if key in report})
        self.retargets.append(record)
        return aligned_g1, aligned_x2, record


class Reference:
    """Continuous G1/X2 timeline; consume window(now), not qpos at an assumed FPS.

    qpos_fps describes the X2 buffer (50 with a postprocessor, otherwise 30).
    g1_qpos always remains at 30 Hz and is never passed to the X2 tracker.
    """

    def __init__(
        self,
        planner: Planner,
        context: np.ndarray,
        command: Command,
        *,
        heading_hold: bool = True,
        heading_gain: float = 1.0,
        postprocessor: ReferencePostprocessor | None = None,
        reference_offset: np.ndarray | None = None,
        idle_policy: str = 'generated',
        zombie_arm_profile: str = 'reach',
        zombie_backward_policy: str = 'mode24',
        zombie_motion_policy: str = 'legacy',
        zombie_backward_speed_scale: float = 1.0,
        zombie_backward_lean_rad: float = 0.0,
        seed_arms_from_x2_stand: bool = False,
    ):
        context = _validate_qpos(context, 38).astype(np.float32)
        if context.shape != (4, 38):
            raise ValueError("X2 seed context must contain four 30 Hz frames")
        self.planner = planner
        self.postprocessor = postprocessor
        if zombie_arm_profile not in ZOMBIE_ARM_PROFILES:
            raise ValueError('zombie_arm_profile must be original, reach or wrist-only')
        self.zombie_arm_profile = zombie_arm_profile
        if zombie_backward_policy not in ZOMBIE_BACKWARD_POLICIES:
            raise ValueError('zombie_backward_policy must be mode24 or reach-walk')
        if zombie_backward_policy == 'reach-walk' and zombie_arm_profile != 'reach':
            raise ValueError('reach-walk backward policy requires the reach arm profile')
        self.zombie_backward_policy = zombie_backward_policy
        if zombie_motion_policy not in ZOMBIE_MOTION_POLICIES:
            raise ValueError('invalid zombie_motion_policy')
        if zombie_motion_policy != 'legacy' and zombie_arm_profile != 'reach':
            raise ValueError('reach-walk motion policy requires the reach arm profile')
        if (isinstance(zombie_backward_speed_scale, bool)
                or not math.isfinite(zombie_backward_speed_scale)
                or not .5 <= zombie_backward_speed_scale <= 1.5):
            raise ValueError('zombie_backward_speed_scale must be finite in [0.5, 1.5]')
        if (zombie_backward_speed_scale != 1. and zombie_backward_policy == 'mode24'
                and zombie_motion_policy == 'legacy'):
            raise ValueError('backward speed scale requires a reach-walk policy')
        if (isinstance(zombie_backward_lean_rad, bool)
                or not math.isfinite(zombie_backward_lean_rad)
                or not 0. <= zombie_backward_lean_rad <= .5):
            raise ValueError('zombie_backward_lean_rad must be finite in [0, 0.5]')
        if (zombie_backward_lean_rad != 0. and zombie_backward_policy == 'mode24'
                and zombie_motion_policy == 'legacy'):
            raise ValueError('backward lean requires a reach-walk policy')
        self.zombie_backward_lean_rad = float(zombie_backward_lean_rad)
        self.zombie_motion_policy = zombie_motion_policy
        self.zombie_backward_speed_scale = float(zombie_backward_speed_scale)
        if idle_policy not in ('generated', 'hold'):
            raise ValueError('idle_policy must be generated or hold')
        self.idle_policy = idle_policy
        self.idle_master = None
        self.idle_diagnostic = {'state': 'generated'}
        self.reference_offset = np.zeros(31) if reference_offset is None else np.array(
            reference_offset, dtype=np.float64, copy=True)
        if self.reference_offset.shape != (31,) or not np.isfinite(self.reference_offset).all():
            raise ValueError('reference_offset must contain 31 finite joint offsets')
        if self.reference_offset.any() and postprocessor is None:
            raise ValueError('reference offsets require a joint-limit postprocessor')
        self.qpos_fps = 50.0 if postprocessor is not None else RAW_FPS
        self.constraint_reports: list[dict] = []
        g1_context = planner.initial_g1_context
        if seed_arms_from_x2_stand and command.motion_mode == 1:
            g1_context = planner.context_with_x2_standing_arms(g1_context, context[0])
        self.heading = FacingTarget(_qpos_yaw(g1_context[0]), command, heading_gain)
        self.heading_hold = bool(heading_hold)
        if heading_hold:
            intent, _ = self.heading.intent(g1_context, command)
        else:
            intent = G1Intent(command, _qpos_yaw(g1_context[-1]))
        intent = self._motion_intent(intent)
        g1 = planner.horizon(g1_context, intent)
        self.g1_qpos, x2, retarget = planner.retarget(g1)
        x2 = self._style_reference(x2, intent)
        x2 = self._offset_reference(x2)
        seed = np.concatenate([context, context[-1:]], axis=0)
        self.qpos = self._process(blend(seed, x2), context[0], np.zeros(31), 0.0)
        self.start = 0.0
        self.next_update = REPLAN_SECONDS
        self.updates: list[dict] = []
        self.initial_retarget = retarget
        if self.idle_policy == 'hold':
            self._capture_idle(command, np.zeros(31))

    def _capture_idle(self, command, incoming_velocity):
        """Consider only a successfully generated, fully constrained horizon."""
        from sonic_idle_reference import eligible_signature, build_idle_plan
        signature = eligible_signature(command, self.heading.yaw)
        self.idle_diagnostic = {'state': 'generated'}
        if signature is None:
            return
        master, diagnostic, report = build_idle_plan(
            self.g1_qpos, self.qpos, start=self.start, x2_fps=self.qpos_fps,
            engine=getattr(self.planner, 'engine', None),
            postprocessor=self.postprocessor, incoming_velocity=incoming_velocity,
            signature=signature)
        self.idle_diagnostic = diagnostic
        if master is None:
            return
        self.idle_master = master
        self.g1_qpos, self.qpos = master.g1_qpos.copy(), master.x2_qpos.copy()
        self.constraint_reports.append({'time': self.start, 'idle_reference_fit': True, **report})

    def _renew_idle(self, now, command, error, anchor):
        """Commit a fresh valid-time packet from one immutable absolute plan."""
        master = self.idle_master
        # Cover the replan period, Tracker preview and the usual recovery
        # reserve. Static extension is intentional only for this checked plan.
        duration = REPLAN_SECONDS + WINDOW_SECONDS + .5 + 1/getattr(self.planner, 'retarget_fps', 15)
        g1_times = now + np.arange(math.ceil(duration*RAW_FPS)+1)/RAW_FPS
        x2_times = now + np.arange(math.ceil(duration*self.qpos_fps)+1)/self.qpos_fps
        g1, qpos = master.sample_g1(g1_times), master.sample_x2(x2_times)
        if not np.array_equal(qpos[0], anchor):
            raise RuntimeError('idle reference lost its committed boundary anchor')
        self.g1_qpos, self.qpos = g1, qpos
        self.start = float(now)
        self.next_update = float(now+REPLAN_SECONDS)
        self.idle_diagnostic = master.diagnostic(now)
        self.updates.append(dict(time=float(now), unblended_joint_jump_rad=0.,
            target_yaw_rad=self.heading.yaw, reference_heading_error_rad=error,
            requested_yaw_rate=command.yaw_rate, planner_yaw_rate=command.yaw_rate,
            planner_mode=0, retarget_seconds=0., retarget_failures=(),
            idle_reference=dict(self.idle_diagnostic)))

    def _style_reference(self, qpos, intent):
        """Select styling on fresh zombie IK, before blending and constraints.

        reach preserves the installed full compensation. wrist-only changes
        two left-wrist coordinates, keeping all other retargeted coordinates.
        original returns the unmodified result. Static zero assets are owned
        by StationaryReferences and are independent of this selection.
        """
        if intent.command.motion_mode != 24 or self.zombie_arm_profile == 'original':
            return qpos
        result = np.array(qpos, dtype=np.float64, copy=True)
        left_wrist = 7 + MUJOCO_JOINT_NAMES.index('left_wrist_yaw_joint')
        left_pitch = 7 + MUJOCO_JOINT_NAMES.index('left_wrist_pitch_joint')
        result[:, left_wrist] = ZOMBIE_LEFT_WRIST_YAW_RAD
        result[:, left_pitch] = ZOMBIE_LEFT_WRIST_PITCH_RAD
        if self.zombie_arm_profile == 'wrist-only':
            return result
        elbow = 7 + MUJOCO_JOINT_NAMES.index('right_elbow_joint')
        shoulder = 7 + MUJOCO_JOINT_NAMES.index('right_shoulder_pitch_joint')
        left_shoulder = 7 + MUJOCO_JOINT_NAMES.index('left_shoulder_roll_joint')
        left_upper_pitch = 7 + MUJOCO_JOINT_NAMES.index('left_shoulder_pitch_joint')
        result[:, elbow] *= ZOMBIE_RIGHT_ELBOW_FLEXION_SCALE
        result[:, shoulder] -= ZOMBIE_RIGHT_SHOULDER_FORWARD_RAD
        result[:, left_shoulder] += ZOMBIE_LEFT_SHOULDER_CLEARANCE_RAD
        result[:, left_upper_pitch] += ZOMBIE_LEFT_SHOULDER_LOWER_RAD
        # The user's common waist bias applies to longitudinal gait only;
        # lateral WALK (including diagonal commands) keeps its generated waist.
        if intent.moving and not intent.reach_lateral:
            waist_pitch = 7 + MUJOCO_JOINT_NAMES.index('waist_pitch_joint')
            result[:, waist_pitch] -= ZOMBIE_WAIST_BACKWARD_RAD
        if intent.moving and (intent.mode == 24 or intent.reach_walk):
            waist_yaw = 7 + MUJOCO_JOINT_NAMES.index('waist_yaw_joint')
            waist_pitch = 7 + MUJOCO_JOINT_NAMES.index('waist_pitch_joint')
            waist_roll = 7 + MUJOCO_JOINT_NAMES.index('waist_roll_joint')
            base = Rotation.from_quat(result[:, [4, 5, 6, 3]])
            before_pitch = base * Rotation.from_euler('z', result[:, waist_yaw])
            matrix = before_pitch.as_matrix()
            neutral_pitch = np.arctan2(matrix[:, 2, 0], matrix[:, 2, 2])
            result[:, waist_pitch] = np.minimum(
                result[:, waist_pitch], neutral_pitch + ZOMBIE_TORSO_FORWARD_LIMIT_RAD)
            result[:, waist_pitch] -= ZOMBIE_WAIST_EXTRA_BACKWARD_RAD
            before_roll = before_pitch * Rotation.from_euler('y', result[:, waist_pitch])
            matrix = before_roll.as_matrix()
            neutral_roll = np.arctan2(-matrix[:, 2, 1], matrix[:, 2, 2])
            result[:, waist_roll] += ZOMBIE_TORSO_LEVEL_BLEND * (
                neutral_roll - result[:, waist_roll])
        if intent.reach_walk:
            result[:, 22:36] = ZOMBIE_REACH_BACKWARD_ARMS
        if intent.reach_backward:
            # Posterior upper-body bias on fresh retreat references only.
            # The root trajectory/heading and leg joints stay model-generated;
            # normal blending and constraints handle entry, reversal and exit.
            lean_weight = (min(1., -intent.command.vx / .1)
                           if intent.motion_policy == 'reach-directional-walk' else 1.)
            result[:, waist_pitch] -= getattr(self, 'zombie_backward_lean_rad', 0.) * lean_weight
        if intent.reach_motion and not intent.reach_backward:
            result[:, waist_pitch] += ZOMBIE_REACH_FORWARD_WAIST_RAD
        return result

    def _offset_reference(self, qpos):
        """Bias only a fresh IK result, before blending and final constraints.

        Never bias an old/committed horizon: it already contains this correction.
        Keep root/G1 context untouched, and let the normal blend and feasible
        projection preserve the incoming pose and velocity at every replan.
        """
        if not self.reference_offset.any():
            return qpos
        result = np.array(qpos, dtype=np.float64, copy=True)
        result[:, 7:] += self.reference_offset
        return result

    def _process(self, raw, anchor, incoming_velocity, now):
        if self.postprocessor is None:
            return raw
        duration = (len(raw) - 1) / RAW_FPS
        times = np.arange(int(math.floor(duration * self.qpos_fps + 1e-8)) + 1) / self.qpos_fps
        desired = sample(raw, times).astype(np.float64)
        desired[0] = anchor  # Preserve the already committed pose without float32 rounding.
        result, report = self.postprocessor.process(desired, 1 / self.qpos_fps, incoming_velocity)
        result = _validate_qpos(result, 38)
        if result.shape != desired.shape or not np.array_equal(result[:, :7], desired[:, :7]):
            raise ValueError("reference postprocessor must preserve shape and root trajectory")
        if not np.array_equal(result[0], anchor):
            raise ValueError("reference postprocessor must preserve the committed first pose")
        self.constraint_reports.append({"time": float(now), **report})
        return result

    def _control_index(self, now):
        frame = (now - self.start) * self.qpos_fps
        if not np.isfinite(frame) or abs(frame - round(frame)) > 1e-6:
            raise ValueError("constrained references require the 50 Hz control time grid")
        index = int(round(frame))
        if index < 0 or index + 46 > len(self.qpos):
            raise ValueError("reference horizon exhausted")
        return index

    def _motion_intent(self, intent: G1Intent) -> G1Intent:
        # Select one complete model gait for the full velocity vector. A Schmitt
        # threshold keeps forward joystick noise from repeatedly changing gait.
        lateral = None
        if self.zombie_motion_policy == 'reach-directional-walk':
            command = intent.command
            was_lateral = getattr(self, '_lateral_walk_active', False)
            threshold = max(.02 if was_lateral else .04,
                            (.1 if was_lateral else .2) * max(command.vx, 0.))
            if command.vx <= 1e-3:
                threshold = 1e-3
            lateral = command.motion_mode == 24 and abs(command.vy) > threshold
            self._lateral_walk_active = lateral
        return replace(intent, backward_policy=self.zombie_backward_policy,
                       motion_policy=self.zombie_motion_policy,
                       backward_speed_scale=self.zombie_backward_speed_scale,
                       lateral_walk_active=lateral)

    def _intent(self, context: np.ndarray, command: Command) -> tuple[G1Intent, float | None]:
        if self.heading_hold:
            intent, error = self.heading.intent(context, command)
        else:
            facing = _qpos_yaw(context[-1]) + command.yaw_rate * REPLAN_SECONDS
            intent, error = G1Intent(command, _wrap_angle(facing)), None
        return self._motion_intent(intent), error

    def update(self, now: float, command: Command) -> None:
        self.heading.advance(now, command)
        if now + 1e-9 < self.next_update:
            return
        offset = now - self.start
        incoming_velocity = np.zeros(31)
        if self.postprocessor is not None:
            index = self._control_index(now)
            if index < 1:
                raise ValueError("replan needs an incoming reference interval")
            anchor = self.qpos[index].copy()
            incoming_velocity = (anchor[7:] - self.qpos[index - 1, 7:]) * self.qpos_fps
        # During a standing plan, sample the original absolute G1 timeline.
        # Re-interpolating a rolling 30 Hz buffer at each .54 s boundary would
        # otherwise gradually alter the context used to resume motion.
        master = self.idle_master
        g1_context = (master.sample_g1(now + np.arange(4)/RAW_FPS) if master is not None
                      else sample(self.g1_qpos, offset + np.arange(4)/RAW_FPS, RAW_FPS))
        intent, error = self._intent(g1_context, command)
        cancelled_idle = None
        if master is not None:
            from sonic_idle_reference import eligible_signature
            if eligible_signature(command, self.heading.yaw) == master.signature:
                self._renew_idle(now, command, error, anchor)
                return
            cancelled_idle = dict(master.diagnostic(now), state='cancelled',
                                  reason='command_or_heading_changed')
            self.idle_master = None
        new_g1 = self.planner.horizon(g1_context, intent)
        old_g1 = (master.sample_g1(now + np.arange(BLEND_FRAMES+1)/RAW_FPS)
                  if master is not None else sample(
                      self.g1_qpos, offset + np.arange(BLEND_FRAMES+1)/RAW_FPS, RAW_FPS))
        new_g1 = blend(old_g1, new_g1)
        aligned_g1, new_x2, retarget = self.planner.retarget(new_g1)
        new_x2 = self._style_reference(new_x2, intent)
        new_x2 = self._offset_reference(new_x2)
        old_x2 = sample(
            self.qpos,
            offset + np.arange(BLEND_FRAMES + 1) / RAW_FPS,
            self.qpos_fps,
        )
        delta = float(np.max(np.abs(new_x2[0, 7:] - old_x2[0, 7:])))
        combined = blend(old_x2, new_x2)
        if self.postprocessor is not None:
            combined = self._process(combined, anchor, incoming_velocity, now)
        self.g1_qpos = aligned_g1
        self.qpos = combined
        self.start = float(now)
        self.next_update = float(now + REPLAN_SECONDS)
        if self.idle_policy == 'hold':
            self._capture_idle(command, incoming_velocity)
            if cancelled_idle is not None:
                self.idle_diagnostic = dict(self.idle_diagnostic, previous_plan=cancelled_idle)
        self.updates.append(
            {
                "time": float(now),
                "unblended_joint_jump_rad": delta,
                "target_yaw_rad": self.heading.yaw,
                "reference_heading_error_rad": error,
                "requested_yaw_rate": command.yaw_rate,
                "planner_yaw_rate": command.yaw_rate,
                "planner_mode": intent.mode,
                "retarget_seconds": retarget["seconds"],
                "retarget_failures": retarget["failures"],
                **({'idle_reference': dict(self.idle_diagnostic)} if self.idle_policy == 'hold' else {}),
            }
        )

    def window(self, now: float) -> np.ndarray:
        if self.postprocessor is not None:
            index = self._control_index(now)
            return self.qpos[index:index + 46].copy()
        return sample(
            self.qpos,
            now - self.start + np.arange(46) / 50,
            RAW_FPS,
        )
