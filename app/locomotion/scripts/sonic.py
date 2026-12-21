#!/usr/bin/env python3
"""Source-build entry point. Original planner/operator modules own control logic."""
import argparse
import math
import os
from pathlib import Path
import platform
import subprocess
import sys

from g1_modes import add_mode_argument
from sonic_deploy_planner import _cpu_selection, _positive_integer

ROOT = Path(__file__).resolve().parents[1]
SONIC_ROOT = ROOT.parents[1]
PY = SONIC_ROOT / 'bin/python'
TRACKER = Path(os.environ['SONIC_LOCOMOTION_TRACKER']) if 'SONIC_LOCOMOTION_TRACKER' in os.environ else (
    SONIC_ROOT / '.build/x86_64/ws/install/lib/agi_x2_deploy_onnx_ref/x2_deploy_onnx_ref'
)


def environment(sim=False):
    env = os.environ.copy()
    env.pop('X2_PLANT_YAML', None)
    env.update(X2_PLANT='vendor_20260823', X2_REPO_ROOT=str(SONIC_ROOT / 'app'),
               X2_ANCHOR_ORI_MODE='body', PYTHONDONTWRITEBYTECODE='1',
               ROS_DOMAIN_ID='87' if sim else env.get('ROS_DOMAIN_ID', '0'),
               ROS_LOCALHOST_ONLY='1' if sim or platform.machine() == 'x86_64' else '0',
               RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    if not sim:
        env['MUJOCO_GL'] = 'disable'
    if not 0 <= int(env['ROS_DOMAIN_ID']) <= 232:
        raise SystemExit('ROS_DOMAIN_ID must be in 0..232')
    if os.environ.get('ONNXRUNTIME_ROOT'):
        env['LD_LIBRARY_PATH'] = str(Path(os.environ['ONNXRUNTIME_ROOT'])/'lib')+':'+env.get('LD_LIBRARY_PATH', '')
    return env


def tracker_model(provider):
    from import_assets import CUDA_GRAPH_MODEL
    if provider == 'cuda' and (ROOT / CUDA_GRAPH_MODEL).is_file():
        return ROOT / CUDA_GRAPH_MODEL, 'graph-high'
    return ROOT / 'policies/x2_sonic_v16ft8_45000_g1.onnx', 'standard'


def tracker_options(args, log, sim):
    import yaml
    provider = args.tracker_provider or ('cpu' if sim else 'cuda')
    model, cuda_mode = tracker_model(provider)
    values = ['--model', str(model), '--input-type', 'zmq', '--zmq-pose-host', '127.0.0.1',
        '--zmq-pose-port', str(17558 if sim else 5558), '--zmq-debug-port', str(17557 if sim else 5557),
        '--wrist-bypass', 'ik', '--head-bypass', 'ref', '--intra-op-threads', '3',
        '--onnx-provider', provider, '--onnx-cuda-mode', cuda_mode,
        '--log-dir', str(log/'tracker'), '--timing-seconds', '600', '--flight-recorder-seconds', '60']
    for key, value in yaml.safe_load((ROOT/'config/tracker_tuning.yaml').read_text()).items():
        if key != 'description':
            values.extend(['--'+key.replace('_', '-'), str(.40 if key == 'max_target_dev_head' else value)])
    return values


def planner_arguments(parser):
    parser.add_argument('--plan', action='store_true', help='Print commands; do not start processes or ROS')
    parser.add_argument('--duration', type=float, default=0.)
    parser.add_argument('--planner-provider', choices=('cpu', 'cuda'), default='cpu')
    parser.add_argument('--g1-horizon-policy', choices=('natural', 'minimum'), default='natural')
    parser.add_argument('--g1-onnx-threads', type=_positive_integer, default=4)
    parser.add_argument('--g1-planner-cpus', type=_cpu_selection)
    parser.add_argument('--planner-scheduling-probe', choices=('off', 'light', 'full'), default='off')
    parser.add_argument('--g1-zombie-arm-profile', choices=('reach', 'wrist-only', 'original'), default='reach')
    parser.add_argument('--g1-zombie-backward-policy', choices=('mode24', 'reach-walk'), default='mode24')
    parser.add_argument('--g1-zombie-motion-policy', choices=('legacy', 'reach-walk', 'reach-directional-walk'), default='legacy')
    parser.add_argument('--g1-zombie-backward-speed-scale', type=float, default=1.)
    parser.add_argument('--g1-zombie-backward-lean-rad', type=float, default=0.)
    add_mode_argument(parser, default=24)


def main():
    parser = argparse.ArgumentParser(description='X2 locomotion: G1 Planner -> X2 retarget -> SONIC Tracker')
    sub = parser.add_subparsers(dest='command', required=True)
    resources = sub.add_parser('assets', help='导入或校验获准的步态资源包')
    resources.add_argument('arguments', nargs=argparse.REMAINDER)
    sub.add_parser('build-native', help='编译本机原生重定向库')
    preflight = sub.add_parser('preflight', help='检查资源、消息和构建产物')
    pc2_provider = 'cuda' if platform.machine() == 'aarch64' and os.environ.get('SONIC_PC2_BACKEND', 'gpu') == 'gpu' else 'cpu'
    preflight.add_argument('--tracker-provider', choices=('cpu', 'cuda'), default=pc2_provider)
    for name in ('sim', 'real'):
        p = sub.add_parser(name)
        planner_arguments(p)
        provider = 'cpu' if name == 'sim' else pc2_provider
        p.set_defaults(planner_provider=provider, mode=1, tracker_path=TRACKER)
        p.add_argument('--headless', action='store_true')
        p.add_argument('--tracker-provider', choices=('cpu', 'cuda'), default=provider)
    for name in ('planner', 'planner-ros'):
        p = sub.add_parser(name)
        planner_arguments(p)
        p.add_argument('--pose-topic', default='/sonic/reference/pose')
        p.add_argument('--initial-heading-rad', type=float, default=0.)
        if name == 'planner':
            p.add_argument('--operator-state', type=Path)
            p.add_argument('--pose-bind-host', default='127.0.0.1')
            p.add_argument('--pose-port', type=int, default=5558)
            p.add_argument('--command-port', type=int, default=5553)
        else:
            p.add_argument('--velocity-topic', default='/sonic/cmd_vel')
            p.add_argument('--gait-service', default='/sonic/set_gait')
            p.add_argument('--command-timeout', type=float, default=.6)
            p.add_argument('--velocity-source', default='')
            p.add_argument('--pose-frame-id', default='world')
    args = parser.parse_args()
    if args.command == 'assets':
        return subprocess.call([sys.executable, str(ROOT / 'scripts/import_assets.py'), *args.arguments])
    if args.command == 'build-native':
        return subprocess.call([
            sys.executable, str(ROOT / 'x2_deploy_pkg/build_sonic_retarget_native.py'),
            '--development', '--output-dir', str(ROOT / 'runtime' / platform.machine() / 'retarget_native'),
        ])
    if args.command == 'preflight' or not args.plan:
        arch = platform.machine()
        if args.command == 'sim' and arch != 'x86_64':
            parser.error('桌面仿真需要 x86_64')
        if args.command == 'real' and (arch != 'aarch64' or not Path('/run/.containerenv').is_file()):
            parser.error('实机入口需要在 ARM64 PC2 Podman 容器内运行')
        from import_assets import verify
        tracker_required = args.command in ('sim', 'real', 'preflight')
        profile = getattr(args, 'tracker_provider', 'cpu')
        if verify(profile, planner_only=not tracker_required):
            parser.error('请先运行 locomotion assets download 准备匹配的步态资源')
        try:
            from aimdk_msgs.msg import McSonicPoseRef, McLocomotionVelocity
            from aimdk_msgs.srv import SetGait
            from x2_retarget_native import _load_native
            _load_native(ROOT / 'runtime' / arch / 'retarget_native')
            if tracker_required:
                result = subprocess.run([str(TRACKER), '--help'], capture_output=True, text=True)
                if result.returncode or '--operator-profile' not in result.stdout:
                    parser.error('共享 Tracker 缺少步态接口，请重新编译')
        except (ImportError, OSError, RuntimeError, ValueError) as exc:
            parser.error(str(exc))
        if args.command == 'preflight':
            if profile == 'cuda':
                import numpy as np
                import onnxruntime as ort
                from sonic_planner_probe import make_inputs
                options = ort.SessionOptions()
                options.enable_cpu_mem_arena = False
                options.add_session_config_entry('session.disable_prepacking', '1')
                model = ROOT / 'third_party/gear_sonic_planner/planner_sonic.onnx'
                session = ort.InferenceSession(str(model), options, providers=['CUDAExecutionProvider', 'CPUExecutionProvider'])
                session.disable_fallback()
                if session.get_providers()[0] != 'CUDAExecutionProvider':
                    parser.error('键盘 Planner 未启用 CUDA，拒绝 CPU 整体回退')
                out = session.run(None, make_inputs(session, .2, 1, 1234))
                if not all(np.isfinite(value).all() for value in out):
                    parser.error('键盘 Planner CUDA 预检输出非有限值')
                print(f'键盘 G1 Planner CUDA 前向预检通过：{session.get_providers()}')
                del session
                model, cuda_mode = tracker_model(profile)
                session = ort.InferenceSession(str(model), options, providers=['CUDAExecutionProvider', 'CPUExecutionProvider'])
                session.disable_fallback()
                if session.get_providers()[0] != 'CUDAExecutionProvider':
                    parser.error('键盘 Tracker 模型未启用 CUDA，拒绝 CPU 整体回退')
                obs = session.get_inputs()[0]
                out = session.run(None, {obs.name: np.zeros((1, 1670), dtype=np.float32)})
                if not all(np.isfinite(value).all() for value in out):
                    parser.error('键盘 Tracker CUDA 预检输出非有限值')
                print(f'键盘 Tracker 模型 CUDA 前向预检通过；实机配置 CUDA mode={cuda_mode}')
            print('步态资源、消息、原生 IK 和 Tracker 接口预检通过。')
            return 0
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error('--duration must be finite and nonnegative')
    if args.mode == 18:
        parser.error('Mode 18 authored/game references are outside this locomotion candidate')
    if args.g1_planner_cpus is not None and args.g1_onnx_threads > len(args.g1_planner_cpus):
        parser.error('--g1-onnx-threads exceeds the selected CPU count')
    if (args.g1_zombie_backward_policy == 'reach-walk' or args.g1_zombie_motion_policy != 'legacy') and args.g1_zombie_arm_profile != 'reach':
        parser.error('reach-walk requires --g1-zombie-arm-profile reach')
    if not math.isfinite(args.g1_zombie_backward_speed_scale) or not .5 <= args.g1_zombie_backward_speed_scale <= 1.5:
        parser.error('Backward speed scale must be in 0.5..1.5')
    if not math.isfinite(args.g1_zombie_backward_lean_rad) or not 0 <= args.g1_zombie_backward_lean_rad <= .5:
        parser.error('Backward lean must be in 0..0.5 rad')
    if (args.g1_zombie_backward_speed_scale != 1. or args.g1_zombie_backward_lean_rad != 0.) and args.g1_zombie_backward_policy == 'mode24' and args.g1_zombie_motion_policy == 'legacy':
        parser.error('Backward scale/lean require a reach-walk policy')
    sim = args.command == 'sim'
    env = environment(sim)
    env['SONIC_G1_HORIZON_POLICY'] = args.g1_horizon_policy
    if args.command in ('sim', 'real'):
        from operator_session import run
        return run(args, ROOT, PY, env, lambda log, s: tracker_options(args, log, s), sim=sim)
    if args.command == 'planner':
        from planner_session import run
    else:
        from planner_ros_session import run
    return run(args, ROOT, PY, env)


if __name__ == '__main__':
    sys.exit(main())
