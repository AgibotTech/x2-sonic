"""Hardware-independent inference contract for the SONIC X2 trackers.

Only NumPy, SciPy and ONNX Runtime are required. No MuJoCo, ROS, Torch,
vendor imports or robot I/O occur here. Joint positions/velocities use the
31-joint MJCF order below; tracker observations/actions use IsaacLab order.
Constants and observation layout are copied from the reviewed sonic-x2
``scripts/eval_x2_mujoco.py`` and checked for parity in the tests.

Action scale is part of each tracker's trained action meaning. It MUST NOT be
recomputed from the robot's deployment KP/KD; this module defines no gains.
"""
from __future__ import annotations

from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation as Rot


NUM_DOFS = 31
NQ = 38
HISTORY_LEN = 10
CONTROL_DT = 0.02
NUM_FUTURE_FRAMES = 10
DT_FUTURE_REF = 0.1
PROP_DIM = 990
TOK_DIM = 680
ACTOR_OBS_DIM = PROP_DIM + TOK_DIM
ACTION_CLIP = 20.0

MUJOCO_JOINT_NAMES = [
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_pitch_joint", "waist_roll_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_joint",
    "left_wrist_yaw_joint", "left_wrist_pitch_joint", "left_wrist_roll_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint",
    "right_wrist_yaw_joint", "right_wrist_pitch_joint", "right_wrist_roll_joint",
    "head_yaw_joint", "head_pitch_joint",
]
IL_TO_MJ_DOF = [
    0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 29, 15, 22, 4, 10,
    30, 16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28,
]
MJ_TO_IL_DOF = [
    0, 3, 6, 9, 14, 19, 1, 4, 7, 10, 15, 20, 2, 5, 8, 12,
    17, 21, 23, 25, 27, 29, 13, 18, 22, 24, 26, 28, 30, 11, 16,
]
WRIST_INDICES = [19, 20, 21, 26, 27, 28]
WRIST_PITCH_ROLL_INDICES = [20, 21, 27, 28]
LEFT_WRIST_YAW_INDEX = MUJOCO_JOINT_NAMES.index('left_wrist_yaw_joint')
LEFT_WRIST_PITCH_INDEX = MUJOCO_JOINT_NAMES.index('left_wrist_pitch_joint')
DEFAULT_DOF = np.array([
    -0.312, 0., 0., 0.669, -0.363, 0.,
    -0.312, 0., 0., 0.669, -0.363, 0.,
    0., 0., 0., 0.2, 0.2, 0., -0.6, 0., 0., 0.,
    0.2, -0.2, 0., -0.6, 0., 0., 0., 0., 0.,
], dtype=np.float64)
# 0.25 * training effort limit / training KP. In particular, no MuJoCo
# ankle KP multiplier or existing real-robot KP/KD is applied to this array.
ACTION_SCALE = np.array([
    0.3027293234752049, 0.3027293234752049, 0.3027293234752049,
    0.3027293234752049, 0.6315513320135467, 0.4210342213423645,
    0.3027293234752049, 0.3027293234752049, 0.3027293234752049,
    0.3027293234752049, 0.6315513320135467, 0.4210342213423645,
    0.7466542707039959, 0.6315513320135467, 0.6315513320135467,
    0.6315513320135467, 0.6315513320135467, 0.4210342213423645,
    0.4210342213423645, 0.4210342213423645, 0.08940104439029803,
    0.08940104439029803, 0.6315513320135467, 0.6315513320135467,
    0.4210342213423645, 0.4210342213423645, 0.4210342213423645,
    0.08940104439029803, 0.08940104439029803, 0.03874045256912915,
    0.008940104439029803,
], dtype=np.float64)

# Author's native v16ft8_45000 G1 pose graph was trained with the
# vendor_20260823 X2 plant. These are 0.25 * training effort / training KP in
# MuJoCo joint order, calculated from that named plant and checked against
# gear_sonic_deploy's policy_parameters.hpp. The simulation deployment path
# also selects the corresponding reference bypass and output treatment for
# this variant; neither changes the training action scale.
V16FT8_45000_G1_ACTION_SCALE = np.array([
    0.2613183777051959, 0.2613183777051959, 0.2613183777051959,
    0.2613183777051959, 0.2578876280489366, 0.48510106461652847,
    0.2613183777051959, 0.2613183777051959, 0.2613183777051959,
    0.2613183777051959, 0.2578876280489366, 0.48510106461652847,
    0.2613183777051959, 0.48510106461652847, 0.48510106461652847,
    0.2578876280489366, 0.2578876280489366, 0.48510106461652847,
    0.48510106461652847, 0.48510106461652847, 0.08940104439029803,
    0.08940104439029803, 0.2578876280489366, 0.2578876280489366,
    0.48510106461652847, 0.48510106461652847, 0.48510106461652847,
    0.08940104439029803, 0.08940104439029803, 0.03874045256912915,
    0.008940104439029803,
], dtype=np.float64)

TRACKER_ACTION_SCALES = {
    "current": ACTION_SCALE,
    "v16ft8-45000-g1": V16FT8_45000_G1_ACTION_SCALE,
}


def action_scale_for_tracker(tracker_variant="current"):
    """Return the pinned MuJoCo-order action scale for a named tracker."""
    if not isinstance(tracker_variant, str) or tracker_variant not in TRACKER_ACTION_SCALES:
        raise ValueError(f"Unknown SONIC Tracker variant: {tracker_variant}")
    return TRACKER_ACTION_SCALES[tracker_variant]


def standing_context(height=.645):
    """Four static 30 Hz neutral poses; no motion-file/back-hands seed."""
    if not np.isfinite(height) or not .6 <= height <= .75:
        raise ValueError("Standing height must be between 0.6 and 0.75 m")
    return np.tile(np.r_[0., 0., height, 1., 0., 0., 0., DEFAULT_DOF], (4, 1)).astype(np.float32)


def _numeric(value, shape, name):
    array = np.asarray(value)
    if array.shape != shape or array.dtype.kind not in "fiu":
        raise ValueError(f"{name} must have numeric shape {shape}, got {array.shape}")
    if not np.isfinite(array).all():
        raise ValueError(f"{name} contains nonfinite values")
    return array.astype(np.float64, copy=True)


def _unit_quat(value, name):
    quat = _numeric(value, (4,), name)
    if not np.isclose(np.linalg.norm(quat), 1.0, rtol=0, atol=1e-3):
        raise ValueError(f"{name} must be a unit quaternion")
    return quat


def validate_qpos(qpos, name="qpos"):
    """Validate one or more root-WXYZ, MJ-order X2 poses, without renormalizing."""
    array = np.asarray(qpos)
    if array.ndim not in (1, 2) or array.shape[-1] != NQ:
        raise ValueError(f"{name} must have shape (38,) or (N, 38)")
    array = _numeric(array, array.shape, name)
    if not np.allclose(np.linalg.norm(array[..., 3:7], axis=-1), 1.0,
                       rtol=0, atol=1e-3):
        raise ValueError(f"{name} has nonunit root quaternions (expected WXYZ)")
    return array


def quat_rotate_inverse(q_wxyz, v):
    """Rotate a 3-vector into the body frame of a body-to-world WXYZ quat."""
    w, x, y, z = _unit_quat(q_wxyz, "q_wxyz")
    vector = _numeric(v, (3,), "v")
    u = np.array([x, y, z])
    t = 2.0 * np.cross(u, vector)
    return vector - w * t + np.cross(u, t)


class ProprioceptionBuffer:
    """Ten primed, oldest-first samples per term; 990 floats in training order.

    Append arguments retain the vendor order (gravity, angular velocity,
    relative joint position, joint velocity, previous executed action).
    Flattened terms are angular velocity, position, velocity, action, gravity.
    The last three joint-valued terms must be in IsaacLab order. Angular
    velocity and gravity must be expressed in the pelvis frame, not torso.
    """

    def __init__(self):
        self.gravity_hist = deque(maxlen=HISTORY_LEN)
        self.angvel_hist = deque(maxlen=HISTORY_LEN)
        self.jpos_hist = deque(maxlen=HISTORY_LEN)
        self.jvel_hist = deque(maxlen=HISTORY_LEN)
        self.action_hist = deque(maxlen=HISTORY_LEN)
        self._primed = False

    def reset(self):
        for hist in self._histories():
            hist.clear()
        self._primed = False

    def _histories(self):
        return (self.angvel_hist, self.jpos_hist, self.jvel_hist,
                self.action_hist, self.gravity_hist)

    def append(self, gravity, angvel, jpos_rel, jvel, action):
        samples = [
            _numeric(angvel, (3,), "angvel"),
            _numeric(jpos_rel, (31,), "jpos_rel"),
            _numeric(jvel, (31,), "jvel"),
            _numeric(action, (31,), "action"),
            _numeric(gravity, (3,), "gravity"),
        ]
        with np.errstate(over="ignore"):
            samples = [sample.astype(np.float32) for sample in samples]
        if not all(np.isfinite(sample).all() for sample in samples):
            raise ValueError("proprioception cannot be represented as finite float32")
        for hist, sample in zip(self._histories(), samples):
            for _ in range(1 if self._primed else HISTORY_LEN):
                hist.append(sample)
        self._primed = True

    def get_flat(self):
        if not self._primed:
            raise RuntimeError("proprioception history has not been primed")
        return np.concatenate([frame for hist in self._histories() for frame in hist]).astype(np.float32)


def build_tokenizer_obs(motion_data, current_time, base_quat_wxyz, motion_fps,
                        *, future_velocity_mode="source-fps"):
    """Build the vendor-compatible 680-vector from one in-memory motion.

    ``motion_data`` is {name: {"dof": (N,31) MJ order,
    "root_rot": (N,4) world XYZW, ...}}. Samples start at current_time and
    continue through t+0.9 seconds. Sampling and end clamping match the vendor;
    callers providing rolling trajectories must ensure that horizon exists.

    Layout intentionally concatenates ALL sampled positions then ALL sampled
    velocities before reshaping to (10,62). The last six columns of each row
    are relative rotation's first two columns flattened in ROW-major order.
    ``source-fps`` matches the existing sim2sim evaluator's backward frame
    difference. ``future-grid`` matches the native v16 pose wire: the current
    token uses the prior 50 Hz frame, then future tokens use adjacent 100 ms
    sampled poses.
    """
    if not motion_data:
        raise ValueError("motion_data is empty")
    motion = next(iter(motion_data.values()))
    dof = np.asarray(motion["dof"])
    if dof.ndim != 2 or dof.shape[1] != NUM_DOFS or len(dof) == 0:
        raise ValueError("motion dof must have nonempty shape (N,31)")
    # Preserve input precision for exact vendor finite differences.
    _numeric(dof, dof.shape, "motion dof")
    quats = _numeric(motion["root_rot"], (len(dof), 4), "motion root_rot")
    if not np.allclose(np.linalg.norm(quats, axis=1), 1., atol=1e-3, rtol=0):
        raise ValueError("motion root_rot contains nonunit XYZW quaternions")
    fps = float(motion_fps)
    time = float(current_time)
    if not np.isfinite(fps) or fps <= 0:
        raise ValueError("motion_fps must be finite and positive")
    if not np.isfinite(time) or time < 0:
        raise ValueError("current_time must be finite and nonnegative")
    if future_velocity_mode not in ("source-fps", "future-grid"):
        raise ValueError("Unknown tokenizer future velocity mode")
    base = _unit_quat(base_quat_wxyz, "base_quat_wxyz")
    current_rot = Rot.from_quat(base[[1, 2, 3, 0]])
    dt = 1. / fps
    # Retain the vendor's scalar time rounding, end clamp, numeric precision
    # and concatenate-before-reshape layout. Batch the ten quaternion products
    # instead of constructing/inverting SciPy rotations on every future row.
    indices = np.array([min(int((time + frame * DT_FUTURE_REF) / dt), len(dof) - 1)
                        for frame in range(NUM_FUTURE_FRAMES)])
    previous = np.maximum(0, indices - 1)
    if future_velocity_mode == "future-grid":
        previous[1:] = indices[:-1]
    velocity = dof[indices] - dof[previous]
    if future_velocity_mode == "future-grid":
        velocity = np.concatenate([velocity[:1] * fps, velocity[1:] / DT_FUTURE_REF])
    else:
        velocity = velocity * fps
    positions = dof[indices][:, IL_TO_MJ_DOF].astype(np.float32)
    velocities = velocity[:, IL_TO_MJ_DOF].astype(np.float32)
    relative = current_rot.inv() * Rot.from_quat(quats[indices])
    orientations = relative.as_matrix()[:, :, :2].reshape(10, 6).astype(np.float32)
    commands = np.concatenate([positions.reshape(-1), velocities.reshape(-1)]).reshape(10, 62)
    result = np.concatenate([commands, orientations], axis=1).reshape(-1).astype(np.float32)
    if not np.isfinite(result).all():
        raise ValueError("tokenizer observation contains nonfinite values")
    return result


class OnnxActor:
    """Fused [tokenizer680, proprioception990] -> 31 IsaacLab-order actions."""

    def __init__(self, onnx_path):
        import onnxruntime as ort

        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        opts.inter_op_num_threads = 1
        opts.add_session_config_entry("session.intra_op.allow_spinning", "0")
        self.session = ort.InferenceSession(str(onnx_path), sess_options=opts,
                                           providers=["CPUExecutionProvider"])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if len(inputs) != 1 or len(outputs) != 1:
            raise ValueError("fused X2 tracker must have exactly one input and one output")
        for node, width in ((inputs[0], ACTOR_OBS_DIM), (outputs[0], NUM_DOFS)):
            if (node.type != "tensor(float)" or len(node.shape) != 2
                    or node.shape[-1] != width
                    or (isinstance(node.shape[0], int) and node.shape[0] != 1)):
                raise ValueError(f"unexpected X2 tracker tensor {node.name}: {node.type} {node.shape}")
        self.input_name, self.output_name = inputs[0].name, outputs[0].name
        self.input_shape, self.output_shape = inputs[0].shape, outputs[0].shape

    def __call__(self, proprioception, tokenizer_obs):
        prop = _numeric(proprioception, (PROP_DIM,), "proprioception")
        tok = _numeric(tokenizer_obs, (TOK_DIM,), "tokenizer_obs")
        with np.errstate(over="ignore"):
            obs = np.concatenate([tok, prop]).astype(np.float32)[None, :]
        if not np.isfinite(obs).all():
            raise ValueError("tracker observation cannot be represented as finite float32")
        result = self.session.run([self.output_name], {self.input_name: obs})[0]
        _numeric(result, (1, NUM_DOFS), "tracker output")
        return np.asarray(result[0], dtype=np.float32).copy()

    def describe(self):
        return (f"input '{self.input_name}' shape={self.input_shape} -> "
                f"output '{self.output_name}' shape={self.output_shape}")


def action_to_targets(action_il, tracker_variant="current"):
    """Return (clipped action_mj, target_mj), preserving training action scale.

    The current frozen tracker fixes all six wrist actions at zero, matching
    its tested sim2sim. The native v16 tracker retains its clipped wrist
    actions in history; deployment overwrites only four wrist targets with
    the IK reference after decoding.
    The returned action (converted to IL order) is the next history sample.
    These are desired joint angles, not motor torques; physical gain, position
    limits, freshness and arming checks belong to the robot deployment layer.
    """
    action = _numeric(action_il, (NUM_DOFS,), "tracker action")
    action_mj = np.clip(action[MJ_TO_IL_DOF], -ACTION_CLIP, ACTION_CLIP)
    if tracker_variant == "current":
        action_mj[WRIST_INDICES] = 0.
    return action_mj, DEFAULT_DOF + action_scale_for_tracker(tracker_variant) * action_mj


def apply_zombie_wrist_reference(target, reference_qpos, *, enabled=False):
    """Follow styled left-wrist yaw/pitch after decoding, preserving action history.

    The G1 IK leaves wrists at zero outside the zombie profile. A nonzero
    styled yaw reference enables these joints; other wrist targets keep their
    existing source. The caller applies its normal target safety limits next.
    """
    if not enabled:
        return target
    reference = _numeric(reference_qpos, (38,), 'wrist reference qpos')
    yaw = reference[7 + LEFT_WRIST_YAW_INDEX]
    if abs(yaw) < 1e-6:
        return target
    result = _numeric(target, (NUM_DOFS,), 'joint target')
    result[LEFT_WRIST_YAW_INDEX] = yaw
    result[LEFT_WRIST_PITCH_INDEX] = reference[7 + LEFT_WRIST_PITCH_INDEX]
    return result


def torso_to_pelvis(quat_wxyz, angular_vel_torso, joint_pos_mj, joint_vel_mj,
                    imu_to_torso_xyzw=None):
    """Recover pelvis world orientation and pelvis-frame angular velocity.

    Returns ``(pelvis_quat_wxyz, pelvis_angular_velocity)``. By default input
    quat maps torso coordinates into world, and angular_vel_torso is a gyro
    vector expressed in torso coordinates (rad/s), NOT world coordinates.

    With a mounting quaternion, ``imu_to_torso_xyzw`` maps IMU coordinates
    into torso coordinates; BOTH input quat and gyro then describe the IMU
    (quat = IMU-to-world, gyro expressed in IMU frame). This handles a fixed
    sensor mounting rotation without applying it twice. XYZW is used only for
    this optional SciPy-style mounting quaternion; world input/output is WXYZ.

    The MJCF chain has no fixed waist rotation: R_pelvis_torso =
    Rz(waist_yaw) @ Ry(waist_pitch) @ Rx(waist_roll). We subtract all three
    relative joint-rate contributions after rotating the torso gyro into the
    pelvis frame. Merely rotating torso gyro would falsely attribute waist
    motion to root angular velocity and corrupt the tracker observations.
    """
    quat = _unit_quat(quat_wxyz, "quat_wxyz")
    gyro = _numeric(angular_vel_torso, (3,), "angular_vel_torso")
    position = _numeric(joint_pos_mj, (NUM_DOFS,), "joint_pos_mj")
    velocity = _numeric(joint_vel_mj, (NUM_DOFS,), "joint_vel_mj")
    world_from_sensor = Rot.from_quat(quat[[1, 2, 3, 0]])
    if imu_to_torso_xyzw is None:
        torso_from_sensor = Rot.identity()
    else:
        mounting = _unit_quat(imu_to_torso_xyzw, "imu_to_torso_xyzw")
        torso_from_sensor = Rot.from_quat(mounting)
    world_from_torso = world_from_sensor * torso_from_sensor.inv()
    gyro_torso = torso_from_sensor.apply(gyro)
    yaw, pitch, roll = position[12:15]
    yaw_rate, pitch_rate, roll_rate = velocity[12:15]
    rz = Rot.from_rotvec([0., 0., yaw])
    ry = Rot.from_rotvec([0., pitch, 0.])
    rx = Rot.from_rotvec([roll, 0., 0.])
    pelvis_from_torso = rz * ry * rx
    world_from_pelvis = world_from_torso * pelvis_from_torso.inv()
    relative_omega_pelvis = (
        np.array([0., 0., yaw_rate])
        + rz.apply([0., pitch_rate, 0.])
        + (rz * ry).apply([roll_rate, 0., 0.])
    )
    omega_pelvis = pelvis_from_torso.apply(gyro_torso) - relative_omega_pelvis
    root_xyzw = world_from_pelvis.as_quat()
    return root_xyzw[[3, 0, 1, 2]], omega_pelvis
