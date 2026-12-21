"""Experimental local runtime for the published frozen-G1-core X2 planner.

This runtime uses a fixed-boundary scheduler and full lookahead horizons. The
author's pc2_kplanner_onnx.py uses a buffer-based scheduler and supports GPU
execution; sharing the ONNX model does not make these runtime paths identical.
Interface conventions are checked against the ONNX graph and probes.
The ONNX intra-op thread count can be set explicitly for diagnosis; the
deployment default remains four threads.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from pathlib import Path
import time

import numpy as np
import onnxruntime as ort
from scipy.spatial.transform import Rotation, Slerp

from sonic_x2_policy import validate_qpos

RAW_FPS = 30.0
REPLAN_SECONDS = 16 / RAW_FPS
BLEND_SECONDS = 4 / RAW_FPS
G1_ZOMBIE_MODE = 24
G1_INJURED_MODE = 19
G1_STEALTH_MODE = 18
MOTION_MODES = (1, 2, 3, G1_INJURED_MODE, G1_ZOMBIE_MODE)


def add_motion_mode_argument(parser):
    def parse_mode(value):
        aliases={'zombie':G1_ZOMBIE_MODE,'injured':G1_INJURED_MODE}
        return aliases[value.lower()] if value.lower() in aliases else int(value)

    parser.add_argument('--mode', type=parse_mode, choices=MOTION_MODES, default=1,
                        metavar='{1,2,3,injured,19,zombie,24}',
                        help='1=slow walk, 2=walk, 3=run; injured/19=G1 injured walk; zombie/24=G1 zombie walk '
                             '(requires --planner-backend g1-retarget); zero translation uses G1 idle')


def validate_backend_motion_mode(command, backend):
    command.intent()
    if backend != 'g1-retarget' and G1_STEALTH_MODE in (command.motion_mode, command.mode_override):
        raise ValueError('Stealth mode 18 requires --planner-backend g1-retarget')
    if backend != 'g1-retarget' and G1_INJURED_MODE in (command.motion_mode, command.mode_override):
        raise ValueError('Injured mode 19 requires --planner-backend g1-retarget')
    if backend != 'g1-retarget' and G1_ZOMBIE_MODE in (command.motion_mode, command.mode_override):
        raise ValueError('Zombie mode 24 requires --planner-backend g1-retarget')


@dataclass(frozen=True)
class Command:
    vx: float = 0.
    vy: float = 0.
    yaw_rate: float = 0.
    height: float = .68
    mode_override: int | None = None
    motion_mode: int = 1
    # Local physics experiments can opt out; other callers keep the old cap.
    max_forward_speed: float | None = 1.0
    max_yaw_rate: float = 0.8

    def intent(self):
        values = np.asarray([self.yaw_rate, self.vy, self.vx, self.height], dtype=np.float32)
        if not np.isfinite(values).all():
            raise ValueError("Command must be finite")
        if self.max_forward_speed is not None:
            if not np.isfinite(self.max_forward_speed) or self.max_forward_speed <= 0:
                raise ValueError("Forward speed limit must be finite and positive, or None")
            if self.vx > self.max_forward_speed:
                raise ValueError(f"Forward command exceeds {self.max_forward_speed} m/s")
        if self.vx < -.6 or abs(self.vy) > .8 or abs(self.yaw_rate) > self.max_yaw_rate:
            raise ValueError(f"Experimental command limits: vx >= -0.6, vy +/-0.8, yaw +/-{self.max_yaw_rate:g}")
        if not .6 <= self.height <= .75:
            raise ValueError("Experimental height limits: 0.6 to 0.75 m")
        if self.mode_override is not None and self.mode_override not in (0, *MOTION_MODES, G1_STEALTH_MODE):
            raise ValueError("External planner mode must be 0, 1, 2, 3, 18, 19 or 24")
        if self.motion_mode not in (*MOTION_MODES, G1_STEALTH_MODE):
            raise ValueError("Selected motion mode must be 1, 2, 3, 18, 19 or 24")
        return values[None]

    @property
    def mode(self):
        if self.mode_override is not None:
            return self.mode_override
        return self.motion_mode if max(abs(self.vx), abs(self.vy), abs(self.yaw_rate)) > 1e-6 else 0


def root_yaw(qpos):
    w, x, y, z = np.asarray(qpos)[3:7]
    return float(np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


class HeadingTarget:
    """World heading intent, integrated on simulation time, never on model output.

    The previous command applies to the elapsed interval. Reading a new command
    at time t cannot retroactively turn the robot over the preceding interval.
    Correction uses the last context frame's heading (t+3/30), matching the
    ONNX target construction. It changes model input, never generated poses.
    """
    def __init__(self, initial_yaw, command, gain=1.):
        if not np.isfinite(initial_yaw) or not np.isfinite(gain) or gain < 0:
            raise ValueError('Heading and nonnegative gain must be finite')
        command.intent()
        self.yaw = float(initial_yaw)
        self.gain = float(gain)
        self.time = 0.
        self.previous_rate = float(command.yaw_rate)

    def advance(self, now, command):
        command.intent()
        if not np.isfinite(now) or now < self.time-1e-10:
            raise ValueError('Heading target requires monotonic finite simulation time')
        self.yaw += self.previous_rate * max(0., now-self.time)
        self.time = float(now)
        self.previous_rate = float(command.yaw_rate)

    def shift(self, delta):
        """Move the absolute world-heading setpoint by ``delta`` radians."""
        if not np.isfinite(delta):
            raise ValueError('Heading shift must be finite')
        self.yaw += float(delta)

    def for_context(self, context, command):
        desired = self.yaw + command.yaw_rate * (3/RAW_FPS)
        error = float(np.arctan2(np.sin(desired-root_yaw(context[-1])),
                                np.cos(desired-root_yaw(context[-1]))))
        rate = float(np.clip(command.yaw_rate+self.gain*error,
                             -command.max_yaw_rate, command.max_yaw_rate))
        # A small heading correction must not turn an idle request into motion
        # mode 1 and accidentally switch the model's action template.
        effective = replace(command, yaw_rate=rate, mode_override=command.mode)
        return effective, error


class ReferenceSampler:
    """Validate/copy a committed plan and build its rotation interpolator once."""
    def __init__(self, sequence, fps=RAW_FPS):
        self.fps = float(fps)
        if not np.isfinite(self.fps) or self.fps <= 0:
            raise ValueError('Reference fps must be finite and positive')
        self.qpos = validate_qpos(sequence)
        if self.qpos.ndim != 2 or len(self.qpos) < 2:
            raise ValueError("Expected >=2 reference frames")
        self.end = (len(self.qpos)-1) / self.fps
        rotations = Rotation.from_quat(self.qpos[:, [4, 5, 6, 3]])
        self.rotations = Slerp(np.arange(len(self.qpos))/self.fps, rotations)
        self.qpos.flags.writeable = False

    def sample(self, times):
        """Interpolate at the declared rate; never hold an exhausted horizon."""
        t = np.asarray(times, dtype=float)
        if not np.isfinite(t).all():
            raise ValueError("Expected finite sample times")
        if np.any(t < -1e-8) or np.any(t > self.end + 1e-8):
            raise ValueError("Reference horizon exhausted")
        t = np.clip(t, 0, self.end)
        frames = t * self.fps
        lo = np.floor(frames).astype(int)
        hi = np.minimum(lo+1, len(self.qpos)-1)
        a = (frames-lo)[..., None]
        out = (1-a)*self.qpos[lo] + a*self.qpos[hi]
        out[..., 3:7] = self.rotations(t.reshape(-1)).as_quat()[:, [3, 0, 1, 2]].reshape(t.shape+(4,))
        return out.astype(np.float32)


def sample(sequence, times):
    return ReferenceSampler(sequence).sample(times)


def blend(old, new, count=4):
    """Cross-fade aligned qpos windows without linear quaternion blending."""
    result = np.array(new, dtype=np.float32, copy=True)
    n = min(count+1, len(old), len(new))
    for i in range(n):
        a = i / count
        result[i] = (1-a)*old[i] + a*new[i]
        r = Rotation.from_quat(np.asarray([old[i], new[i]])[:, [4, 5, 6, 3]])
        result[i, 3:7] = Slerp([0., 1.], r)([a]).as_quat()[0, [3, 0, 1, 2]]
    return result


class Planner:
    """Native X2 ONNX Planner; ``onnx_threads`` defaults to the deployed four."""

    def __init__(self, model: Path, seed=1234, *, onnx_threads=4, execution_provider='cpu'):
        if (isinstance(seed, (bool, np.bool_)) or not isinstance(seed, (int, np.integer))
                or not 0 <= seed < 2**63):
            raise ValueError('Planner seed must be a nonnegative int64')
        if isinstance(onnx_threads, bool) or not isinstance(onnx_threads, int) or onnx_threads < 1:
            raise ValueError('ONNX intra-op thread count must be a positive integer')
        if execution_provider not in ('cpu', 'cuda'):
            raise ValueError('X2 Planner execution provider must be cpu or cuda')
        providers = ['CPUExecutionProvider']
        if execution_provider == 'cuda':
            available = ort.get_available_providers()
            if 'CUDAExecutionProvider' not in available:
                raise RuntimeError('X2 Planner CUDA requested, but this ONNX Runtime has no '
                                   f'CUDAExecutionProvider; available={available}. '
                                   'Use a JetPack-compatible GPU build; CPU fallback is refused.')
            providers = ['CUDAExecutionProvider', 'CPUExecutionProvider']
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = onnx_threads
        opts.inter_op_num_threads = 1
        opts.add_session_config_entry("session.intra_op.allow_spinning", "0")
        opts.add_session_config_entry("session.inter_op.allow_spinning", "0")
        self.session = ort.InferenceSession(str(model), opts, providers=providers)
        self.execution_provider = execution_provider
        self.active_providers = self.session.get_providers()
        if execution_provider == 'cuda':
            if 'CUDAExecutionProvider' not in self.active_providers:
                raise RuntimeError('X2 Planner CUDA failed to initialize; '
                                   f'active providers={self.active_providers}. '
                                   'CPU fallback is refused.')
            # CPU kernels for unsupported graph nodes remain permitted, but
            # a failed CUDA run must not retry the whole session on CPU.
            self.session.disable_fallback()
        inputs = self.session.get_inputs()
        self.input_names = tuple(node.name for node in inputs)
        self.input_signature = [{'name': node.name, 'shape': list(node.shape), 'type': node.type}
                                for node in inputs]
        actual = {node.name: (tuple(node.shape), node.type) for node in inputs}
        velocity_inputs = {'context_mujoco_qpos': ((1, 4, 38), 'tensor(float)'),
                           'velocity_intent': ((1, 4), 'tensor(float)')}
        template_inputs = {**velocity_inputs, 'mode': ((1,), 'tensor(int64)'),
                           'random_seed': ((1,), 'tensor(int64)')}
        if len(actual) != len(inputs) or actual not in (velocity_inputs, template_inputs):
            raise ValueError('Unexpected X2 planner interface')
        self.mode_seed_inputs = actual == template_inputs
        self.seed = int(seed)
        self.onnx_threads = onnx_threads
        self.calls = []

    def predict(self, context, command):
        validate_backend_motion_mode(command, 'x2')
        context = validate_qpos(context)
        if context.shape != (4, 38):
            raise ValueError('Planner needs four 30 Hz context frames')
        inputs = {'context_mujoco_qpos': context[None].astype(np.float32),
                  'velocity_intent': command.intent()}
        if self.mode_seed_inputs:
            inputs.update(mode=np.array([command.mode], dtype=np.int64),
                          random_seed=np.array([self.seed], dtype=np.int64))
        start = time.perf_counter()
        qpos, n = self.session.run(['mujoco_qpos', 'num_pred_frames'], inputs)
        seconds = time.perf_counter()-start
        if (qpos.shape != (1, 64, 38) or n.shape != (1,)
                or n.dtype.kind not in 'iu' or not 4 < n[0] <= 64):
            raise RuntimeError('Invalid planner output shape/count')
        result = validate_qpos(qpos[0, :int(n[0])]).astype(np.float32)
        self.calls.append({'seconds': seconds, 'valid_frames': int(n[0]),
                           'command': command.__dict__, 'requested_mode': command.mode,
                           'mode': command.mode if self.mode_seed_inputs else None,
                           'mode_input_sent': self.mode_seed_inputs,
                           'random_seed': self.seed if self.mode_seed_inputs else None,
                           'random_seed_input_sent': self.mode_seed_inputs})
        return result

    def horizon(self, context, command):
        result = self.predict(context, command)
        # Some modes return <0.9s. Extend with another prediction rather than
        # padding unknown future reference poses with repeated last frames.
        required = REPLAN_SECONDS + .9 + .04
        for _ in range(6):
            if (len(result)-1)/RAW_FPS >= required:
                return result
            start = len(result)-4
            new = self.predict(result[start:start+4], command)
            new = blend(result[start:], new)
            result = np.concatenate([result[:start], new])
        raise RuntimeError('Could not generate a sufficiently long planner horizon')


class Reference:
    """Reference-autoregressive planner; tracker, not planner, sees actual state."""
    def __init__(self, planner, context, command, *, heading_hold=True, heading_gain=1.,
                 initial_pose=None):
        self.planner = planner
        self.heading = HeadingTarget(root_yaw(context[0]), command, heading_gain) if heading_hold else None
        effective = self.heading.for_context(context, command)[0] if self.heading else command
        if initial_pose is None:
            self.qpos = planner.horizon(context, effective)
        else:
            command.intent()
            pose = validate_qpos(initial_pose, 'initial standing pose')
            if pose.shape != (38,):
                raise ValueError('Initial standing pose must have shape (38,)')
            if command.mode != 0 or max(abs(command.vx), abs(command.vy), abs(command.yaw_rate)) > 1e-6:
                raise ValueError('Initial standing pose requires a zero-motion command')
            # A fixed anchor is a deliberately stationary finite trajectory,
            # not a generated idle prediction. Moving plans still use ONNX.
            self.qpos = np.repeat(pose[None], 64, axis=0)
        self.start = 0.
        self.next_update = REPLAN_SECONDS
        self.updates = []
        self._standing_pose = None
        self._standing_master = None
        self._standing_signature = None
        self.standing_events = []
        self.standing_entries = self.standing_renewals = self.standing_exits = 0

    def configure_standing_hold(self, pose, command, *, blend_seconds=.8, initial_hold=False):
        """Use the bounded preparation stance, after startup heading anchoring.

        Only this deliberately constructed standing trajectory has a known
        stationary tail. Ordinary generated plans still reject exhaustion.
        Tracker observations/actions and motor targets are never frozen here.
        """
        command.intent()
        pose = validate_qpos(np.asarray(pose)[None])
        if pose.shape != (1, 38):
            raise ValueError('Standing hold needs one X2 pose')
        if not np.isfinite(blend_seconds) or not .2 <= blend_seconds <= 1.6:
            raise ValueError('Standing blend must be between 0.2 and 1.6 seconds')
        if self.start != 0. or self.standing_events:
            raise RuntimeError('Standing hold must be configured before tracking starts')
        self._standing_pose = pose[0].copy()
        self._standing_height = float(command.height)
        # Include an exact terminal sample on the model's 30 Hz grid.
        self._standing_blend_seconds = np.ceil(blend_seconds * RAW_FPS - 1e-9) / RAW_FPS
        if initial_hold:
            self._enter_standing_hold(0., initial=True)
            self.updates.append(dict(time=0., kind='standing_hold_enter',
                                     stopped_at=0., transition_seconds=0.))

    def _standing_goal(self):
        return self.heading.yaw if self.heading else root_yaw(self.qpos[0])

    def _enter_standing_hold(self, now, *, initial=False):
        target = self._standing_pose.copy()
        goal = self._standing_goal()
        rotation = (Rotation.from_euler('z', goal - root_yaw(target))
                    * Rotation.from_quat(target[[4, 5, 6, 3]]))
        target[3:7] = rotation.as_quat()[[3, 0, 1, 2]]
        times = np.arange(64) / RAW_FPS
        duration = 0. if initial else self._standing_blend_seconds
        if initial:
            frames = np.repeat(target[None], len(times), axis=0)
        else:
            # Decelerate progress along the already committed path. The clock
            # rate starts at 1 and smoothly reaches 0, advancing only T/2.
            # This avoids rewinding XY to the robot's preparation location.
            u = np.clip(times / duration, 0., 1.)
            path_time = duration * (u - u**3 + .5*u**4)
            old = sample(self.qpos, now - self.start + path_time)
            target[:2] = old[-1, :2]
            weight = 10*u**3 - 15*u**4 + 6*u**5
            frames = (1.-weight[:, None])*old + weight[:, None]*target
            frames[:, :2] = old[:, :2]
            old_rotation = Rotation.from_quat(old[:, [4, 5, 6, 3]])
            delta = (old_rotation.inv() * rotation).as_rotvec()
            frames[:, 3:7] = (old_rotation * Rotation.from_rotvec(
                weight[:, None]*delta)).as_quat()[:, [3, 0, 1, 2]]
            frames[times >= duration - 1e-9] = target
        self._standing_master = ReferenceSampler(frames)
        self._standing_master_start = float(now)
        self._standing_signature = (self._standing_height, float(goal))
        self.standing_entries += 1
        self.standing_events.append(dict(time=float(now), kind='enter',
                                         stopped_at=float(now+duration)))
        self.qpos = self._standing_master.qpos.copy().astype(np.float32)
        self.start = float(now)
        self.next_update = now + REPLAN_SECONDS

    def standing_status(self, now):
        """Report the reference selected at playback time, not future planning."""
        for event in reversed(self.standing_events):
            if event['time'] <= now + 1e-9:
                if event['kind'] == 'exit':
                    return 'GENERATED'
                return 'SETTLING' if now < event['stopped_at']-1e-9 else 'HOLDING'
        return 'GENERATED'

    def standing_diagnostics(self):
        return dict(configured=self._standing_pose is not None,
                    blend_seconds=(float(self._standing_blend_seconds)
                                   if self._standing_pose is not None else None),
                    entries=self.standing_entries, renewals=self.standing_renewals,
                    exits=self.standing_exits, events=[dict(e) for e in self.standing_events],
                    reference_only=True, tracker_continues=True,
                    held_pose=(self._standing_master.qpos[-1].tolist()
                               if self._standing_master is not None else None))

    def update(self, now, command, *, standing_hold=False):
        if self.heading:
            self.heading.advance(now, command)
        if now + 1e-9 < self.next_update:
            return
        eligible = (standing_hold and self._standing_pose is not None
                    and max(abs(command.vx), abs(command.vy), abs(command.yaw_rate)) <= 1e-6
                    and command.mode == 0
                    and abs(command.height - self._standing_height) <= 1e-6)
        if eligible:
            goal = self._standing_goal()
            unchanged = (self._standing_signature is not None
                         and abs(np.arctan2(np.sin(goal-self._standing_signature[1]),
                                            np.cos(goal-self._standing_signature[1]))) <= 1e-8)
            if unchanged:
                # Renew the finite, explicitly stationary horizon at the same
                # boundaries/IPC deadlines as moving references, without ONNX.
                times = now-self._standing_master_start + np.arange(64)/RAW_FPS
                self.qpos = self._standing_master.sample(np.minimum(times, self._standing_master.end))
                self.start = now
                self.next_update = now+REPLAN_SECONDS
                self.standing_renewals += 1
                kind = 'standing_hold_renewal'
            else:
                self._enter_standing_hold(now)
                kind = 'standing_hold_enter'
            self.updates.append(dict(time=now, kind=kind, target_yaw_rad=float(goal),
                                     stopped_at=self.standing_events[-1]['stopped_at'],
                                     planner_inference=False))
            return
        if self._standing_master is not None:
            self.standing_events.append(dict(time=float(now), kind='exit'))
            self.standing_exits += 1
            self._standing_master = self._standing_signature = None
        offset = now-self.start
        context = sample(self.qpos, offset+np.arange(4)/RAW_FPS)
        effective, error = self.heading.for_context(context, command) if self.heading else (command, None)
        new = self.planner.horizon(context, effective)
        old = sample(self.qpos, offset+np.arange(5)/RAW_FPS)
        delta = float(np.max(np.abs(new[0, 7:]-old[0, 7:])))
        self.qpos = blend(old, new)
        self.start = now
        self.next_update = now+REPLAN_SECONDS
        self.updates.append({'time': now, 'kind': 'generated', 'planner_inference': True,
                             'unblended_joint_jump_rad': delta,
                             'target_yaw_rad': self.heading.yaw if self.heading else None,
                             'reference_heading_error_rad': error,
                             'requested_yaw_rate': command.yaw_rate,
                             'planner_yaw_rate': effective.yaw_rate,
                             'planner_mode': effective.mode})

    def window(self, now):
        return sample(self.qpos, now-self.start+np.arange(46)/50)
