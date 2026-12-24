#!/usr/bin/env python3
"""Validation harness for the frozen GEAR-SONIC kinematic planner.

This only probes ``planner_sonic.onnx``. It does not run the G1 policy decoder,
an X2 controller, or PPO training. The planner returns a fixed 64-frame
tensor, but only the first ``num_pred_frames`` entries are valid; the remaining
entries are padding and must not be used for analysis.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import numpy as np
import onnxruntime as ort


G1_HOME_QPOS = np.asarray([
    # root xyz + quaternion (MuJoCo wxyz)
    0.0, 0.0, 0.783675, 1.0, 0.0, 0.0, 0.0,
    # left leg: hip pitch/roll/yaw, knee, ankle pitch/roll
    -0.1, 0.0, 0.0, 0.3, -0.2, 0.0,
    # right leg
    -0.1, 0.0, 0.0, 0.3, -0.2, 0.0,
    # waist yaw/roll/pitch
    0.0, 0.0, 0.0,
    # left arm: shoulder pitch/roll/yaw, elbow, wrist roll/pitch/yaw
    0.2, 0.2, 0.0, 1.28, 0.0, 0.0, 0.0,
    # right arm
    0.2, -0.2, 0.0, 1.28, 0.0, 0.0, 0.0,
], dtype=np.float32)

G1_KNEES_BENT_QPOS = np.asarray([
    0.0, 0.0, 0.76, 1.0, 0.0, 0.0, 0.0,
    -0.312, 0.0, 0.0, 0.669, -0.363, 0.0,
    -0.312, 0.0, 0.0, 0.669, -0.363, 0.0,
    0.0, 0.0, 0.0,
    0.2, 0.2, 0.0, 0.6, 0.0, 0.0, 0.0,
    0.2, -0.2, 0.0, 0.6, 0.0, 0.0, 0.0,
], dtype=np.float32)

# The released SONIC deployment repository uses this 29-DoF body default for
# its lower-body/G1 configuration.  The planner receives the robot's measured
# arm joints at runtime; keeping this second pose lets us check both common
# initialization conventions without changing the frozen model.
G1_DEPLOY_DEFAULT_QPOS = np.asarray([
    0.0, 0.0, 0.788740, 1.0, 0.0, 0.0, 0.0,
    -0.1, 0.0, 0.0, 0.3, -0.2, 0.0,
    -0.1, 0.0, 0.0, 0.3, -0.2, 0.0,
    0.0, 0.0, 0.0,
    *([0.0] * 14),
], dtype=np.float32)


def _yaw_from_quat(q: np.ndarray) -> np.ndarray:
    """Return yaw for [w, x, y, z] quaternions."""
    w, x, y, z = np.moveaxis(q, -1, 0)
    return np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _mujoco_feet(qtraj: np.ndarray, xml_path: Path | None) -> np.ndarray | None:
    """Compute left/right foot site positions when a G1 MJCF is available."""
    if xml_path is None:
        return None
    try:
        import mujoco
    except ImportError:
        return None
    if not xml_path.is_file():
        return None
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    site_ids = [
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "left_foot"),
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "right_foot"),
    ]
    if min(site_ids) < 0:
        return None
    feet = np.empty((len(qtraj), 2, 3), dtype=np.float32)
    for i, qpos in enumerate(qtraj):
        data.qpos[:] = qpos
        mujoco.mj_forward(model, data)
        feet[i] = data.site_xpos[site_ids]
    return feet


def make_inputs(
    session: ort.InferenceSession,
    speed: float,
    mode: int,
    seed: int,
    pose: str = "deploy_default",
):
    # G1 qpos layout is 7 floating root coordinates (xyz + quat wxyz) + 29 joints.
    poses = {
        "home": G1_HOME_QPOS,
        "knees_bent": G1_KNEES_BENT_QPOS,
        "deploy_default": G1_DEPLOY_DEFAULT_QPOS,
        "zero": np.asarray([
            0.0, 0.0, 0.788740, 1.0, 0.0, 0.0, 0.0,
            *([0.0] * 29),
        ], dtype=np.float32),
    }
    if pose not in poses:
        raise ValueError(f"unknown pose {pose!r}; choose from {', '.join(poses)}")
    qpos = np.broadcast_to(poses[pose], (1, 4, 36)).copy()
    # Keep all four context frames equal for a stationary, upright initial state.
    return {
        "context_mujoco_qpos": qpos,
        "target_vel": np.asarray([speed], dtype=np.float32),
        "mode": np.asarray([mode], dtype=np.int64),
        "movement_direction": np.asarray([[1.0, 0.0, 0.0]], dtype=np.float32),
        "facing_direction": np.asarray([[1.0, 0.0, 0.0]], dtype=np.float32),
        "random_seed": np.asarray([seed], dtype=np.int64),
        # Despite the boolean semantics, the released ONNX signature uses int64.
        "has_specific_target": np.asarray([[0]], dtype=np.int64),
        "specific_target_positions": np.zeros((1, 4, 3), dtype=np.float32),
        "specific_target_headings": np.zeros((1, 4), dtype=np.float32),
        # The released 11-token planner accepts horizons from 6 to 16
        # tokens (24 to 64 frames).  This is a binary mask, not a frame count;
        # the official Python example enables every horizon. The released C++
        # runtime restricts this mask; ``--max-tokens`` reproduces that below.
        "allowed_pred_num_tokens": np.ones((1, 11), dtype=np.int64),
        "height": np.asarray([-1.0], dtype=np.float32),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", type=Path, default=Path(__file__).resolve().parents[2] / "models/planner_sonic.onnx")
    ap.add_argument("--speed", type=float, default=0.3)
    ap.add_argument("--mode", type=int, default=1, help="1=SLOW_WALK, 2=WALK, 3=RUN")
    ap.add_argument("--seed", type=int, default=1234)
    ap.add_argument(
        "--pose",
        choices=("home", "knees_bent", "deploy_default", "zero"),
        default="deploy_default",
        help="G1 context pose; deploy_default follows the released runtime configuration",
    )
    ap.add_argument("--providers", nargs="*", default=["CPUExecutionProvider"])
    ap.add_argument("--sweep", action="store_true", help="run the initial locomotion command grid")
    ap.add_argument(
        "--g1-xml",
        type=Path,
        default=Path(__file__).resolve().parents[1]/"assets/unitree_g1/xmls/g1.xml",
        help="optional G1 MJCF used to compute foot trajectories",
    )
    # The ONNX planner emits qpos at 30 Hz.  SONIC's C++ backend later
    # resamples this sequence to its 50 Hz controller; do not use 0.02 s when
    # measuring the raw planner horizon or velocity.
    ap.add_argument("--dt", type=float, default=1.0 / 30.0, help="raw planner frame period in seconds (30 Hz)")
    ap.add_argument(
        "--max-tokens", type=int, default=11,
        help="largest allowed horizon token (6..16); 11 matches the released C++ ONNX backend default",
    )
    ap.add_argument("--save", type=Path, default=Path("artifacts/sonic_planner_probe.npz"))
    ap.add_argument(
        "--report", type=Path, default=Path("artifacts/sonic_planner_validation.json"),
        help="JSON summary written alongside the trajectories",
    )
    args = ap.parse_args()

    if not 6 <= args.max_tokens <= 16:
        raise SystemExit("--max-tokens must be between 6 and 16")

    if not args.model.is_file():
        raise SystemExit(f"model not found: {args.model}")
    sess = ort.InferenceSession(str(args.model), providers=args.providers)
    print("providers:", sess.get_providers())
    print("inputs:")
    for x in sess.get_inputs():
        print(f"  {x.name}: shape={x.shape}, type={x.type}")
    print("outputs:")
    for x in sess.get_outputs():
        print(f"  {x.name}: shape={x.shape}, type={x.type}")

    cases = [(args.mode, args.speed, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0), "requested")]
    if args.sweep:
        cases = [
            (1, 0.2, (1, 0, 0), (1, 0, 0), "slow_walk_02"),
            (1, 0.3, (1, 0, 0), (1, 0, 0), "slow_walk_03"),
            (1, 0.6, (1, 0, 0), (1, 0, 0), "slow_walk_06"),
            (2, 0.6, (1, 0, 0), (1, 0, 0), "walk_06"),
            (3, 1.5, (1, 0, 0), (1, 0, 0), "run_15"),
            # Pure backward translation while retaining a +x heading.  A
            # -x facing vector would intentionally ask the planner to turn
            # around, so it is kept as a separate facing-direction test.
            (1, 0.3, (-1, 0, 0), (1, 0, 0), "backward_03"),
            (1, 0.3, (0, 1, 0), (1, 0, 0), "strafe_left_03"),
            (1, 0.3, (0, -1, 0), (1, 0, 0), "strafe_right_03"),
            (1, 0.3, (1, 0, 0), (0, 1, 0), "forward_face_left_03"),
            # Facing changes trigger replanning even in the static IDLE mode;
            # a near-zero movement vector asks for an in-place turn.
            (0, -1.0, (0, 0, 0), (0, 1, 0), "turn_left_in_place"),
            (0, -1.0, (0, 0, 0), (0, -1, 0), "turn_right_in_place"),
            (0, -1.0, (0, 0, 0), (1, 0, 0), "idle_stationary"),
        ]
    records = {}
    summary = {}
    for mode, speed, move, face, label in cases:
        inputs = make_inputs(sess, speed, mode, args.seed, args.pose)
        # The default reproduces the released C++ ONNX backend. Set
        # ``--max-tokens 16`` to reproduce the all-horizons Python example.
        if args.max_tokens < 16:
            inputs["allowed_pred_num_tokens"][:, args.max_tokens - 6 + 1 :] = 0
        inputs["movement_direction"] = np.asarray([move], dtype=np.float32)
        inputs["facing_direction"] = np.asarray([face], dtype=np.float32)
        try:
            q, n = sess.run(None, inputs)
        except Exception as exc:
            print("planner inference failed:", type(exc).__name__, exc)
            print("input dtypes:", {k: v.dtype.str for k, v in inputs.items()})
            raise
        q = np.asarray(q)
        n = np.asarray(n)
        reported_frames = int(n[0])
        if not 1 <= reported_frames <= q.shape[1]:
            raise RuntimeError(f"invalid num_pred_frames={reported_frames}")
        num_frames = reported_frames
        pred = q[0, :num_frames].astype(np.float32, copy=True)
        records[label] = pred
        root = pred[:, :7]
        disp = root[-1, :3] - root[0, :3]
        duration = (num_frames - 1) * args.dt
        root_xy_vel = disp[:2] / max(duration, 1e-6)
        yaw = _yaw_from_quat(root[:, 3:7])
        yaw_delta = float(np.unwrap(yaw)[-1] - np.unwrap(yaw)[0])
        root_vel = np.diff(root[:, :3], axis=0) / args.dt if num_frames > 1 else np.zeros((0, 3))
        joint_vel = np.diff(pred[:, 7:], axis=0) / args.dt if num_frames > 1 else np.zeros((0, 29))
        joint_acc = np.diff(joint_vel, axis=0) / args.dt if num_frames > 2 else np.zeros((0, 29))
        feet = _mujoco_feet(pred, args.g1_xml)
        foot_disp = None if feet is None else feet[-1] - feet[0]
        qnorm = np.linalg.norm(root[:, 3:7], axis=1)
        joint_delta0 = float(np.max(np.abs(pred[0, 7:] - inputs["context_mujoco_qpos"][0, 0, 7:])))
        print(
            f"{label}: pose={args.pose} mode={mode} target_vel={speed:.2f} "
            f"num_pred_frames={num_frames} finite={bool(np.isfinite(pred).all())} "
            f"duration={duration:.3f}s root_xy_vel={root_xy_vel.tolist()} "
            f"root_disp={disp.tolist()} root_z=[{float(root[:, 2].min()):.4f}, "
            f"{float(root[:, 2].max()):.4f}] qnorm_err={float(np.max(np.abs(qnorm - 1))):.2e} "
            f"initial_joint_jump={joint_delta0:.3f} "
            f"yaw_delta={yaw_delta:.4f} root_speed_mean={float(np.linalg.norm(root_vel, axis=1).mean()) if len(root_vel) else 0.0:.3f} "
            f"joint_range=[{float(np.min(pred[:, 7:])):.3f}, {float(np.max(pred[:, 7:])):.3f}] "
            f"foot_disp={None if foot_disp is None else np.round(foot_disp, 4).tolist()}"
        )
        summary[label] = {
            "mode": mode,
            "target_vel": speed,
            "num_pred_frames": num_frames,
            "valid_fraction": num_frames / q.shape[1],
            "finite": bool(np.isfinite(pred).all()),
            "root_displacement_xyz": disp.tolist(),
            "root_xy_velocity_mps": root_xy_vel.tolist(),
            "root_speed_mean_mps": float(np.linalg.norm(root_vel, axis=1).mean()) if len(root_vel) else 0.0,
            "root_speed_max_mps": float(np.linalg.norm(root_vel, axis=1).max()) if len(root_vel) else 0.0,
            "root_height_range_m": [float(root[:, 2].min()), float(root[:, 2].max())],
            "yaw_delta_rad": yaw_delta,
            "quaternion_norm_max_error": float(np.max(np.abs(qnorm - 1))),
            "initial_joint_jump_max_rad": joint_delta0,
            "joint_position_range_rad": [float(np.min(pred[:, 7:])), float(np.max(pred[:, 7:]))],
            "joint_velocity_max_rad_s": float(np.max(np.abs(joint_vel))) if joint_vel.size else 0.0,
            "joint_acceleration_max_rad_s2": float(np.max(np.abs(joint_acc))) if joint_acc.size else 0.0,
            "foot_displacement_xyz": None if foot_disp is None else foot_disp.tolist(),
            "foot_height_range_m": None if feet is None else [float(feet[:, :, 2].min()), float(feet[:, :, 2].max())],
        }
    args.save.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.save, **records)
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps({
        "model": str(args.model),
        "providers": sess.get_providers(),
        "initial_pose": args.pose,
        "dt": args.dt,
        "allowed_token_range": [6, args.max_tokens],
        "g1_xml": str(args.g1_xml) if args.g1_xml else None,
        "cases": summary,
    }, indent=2) + "\n")
    print("saved:", args.save)
    print("report:", args.report)


if __name__ == "__main__":
    main()
