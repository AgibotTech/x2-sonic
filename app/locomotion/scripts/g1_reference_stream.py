#!/usr/bin/env python3
"""Original G1/IK pipeline -> current teleop C++ pose-reference interface."""
from pathlib import Path
import argparse
from dataclasses import replace
import json
from collections import Counter
import signal
import math
import os
import platform
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/'tools'), str(ROOT/'x2_deploy_pkg')]
import numpy as np
from sonic_x2_policy import MUJOCO_JOINT_NAMES, standing_context
from sonic_x2_planner import Command
from sonic_planner_worker import PlannerWorker
from sonic_deploy_planner import G1DeployPipeline, _cpu_selection, _positive_integer
from gear_sonic.utils.pose_pipeline.wire import pack_pose_message
from g1_modes import KEYBOARD_MAX_YAW_RATE, add_mode_argument, decode_command, stopped_command, MODE_NAMES
from reference_clock import ReferenceClock
from blocked_step import validate_event, ReverseHistory
from publisher_io import LatestJsonReader,LatestJsonWriter
from planner_recovery import AutoStopRecovery, PlannerUnavailable, WorkerRestarter, planner_call
from zero_speed_reference import (ArmReferenceLimiter, at_location, blend_window,
                                  smooth_arm_motion_start, transition_seconds, yaw, wrapped,
                                  StationaryReferences)


def payload(window, tick, estop=False):
    """10 real frames at 0.1 s intervals; quaternions cross wxyz -> xyzw once."""
    w = np.asarray(window, dtype=np.float32)
    if w.shape != (46, 38) or not np.isfinite(w).all():
        raise ValueError('Expected finite 46x38 reference window')
    slots = w[::5]
    fields = {
        'joint_pos_mj': slots[0, 7:].copy(),
        'root_quat_xyzw': slots[0, [4, 5, 6, 3]].copy(),
        'joint_pos_mj_future': slots[1:, 7:].copy(),
        'root_quat_xyzw_future': slots[1:, [4, 5, 6, 3]].copy(),
        'joint_vel_mj_future': np.diff(slots[:, 7:], axis=0)/.1,
        'future_dt_s': np.array([.1], np.float32),
        'frame_index': np.array([tick], np.int64),
        'frame_index_future': tick+np.arange(1, 10, dtype=np.int64)*5,
        'root_xy_world': slots[0, :2].copy(),
        'root_z_world': slots[0, 2:3].copy(),
        'estop': np.array([float(estop)], np.float32),
    }
    return fields


def make_options(provider,horizon_policy='natural',zombie_arm_profile='reach',zombie_backward_policy='mode24',
                 zombie_motion_policy='legacy',zombie_backward_speed_scale=1.,onnx_threads=4,planner_cpus=None,
                 zombie_backward_lean_rad=0.):
    return dict(g1_xml=ROOT/'assets/unitree_g1/xmls/g1.xml',
        retarget_x2_xml=ROOT/'x2_urdf/X2_URDF-v1.3.0/x2_ultra.xml',
        retarget_x2_urdf=ROOT/'x2_urdf/X2_URDF-v1.3.0/x2_ultra_simple_collision.urdf',
        reference_limits=ROOT/'x2_config/joint_gains.yaml',
        retarget_fps=15, retarget_max_nfev=10, retarget_solver='bounded-gn-native',
        retarget_native_library_dir=ROOT/'runtime'/platform.machine()/'retarget_native',
        retarget_contact='rolling', reference_fit='joint',
        g1_horizon_policy=horizon_policy, g1_idle_policy='generated',
        g1_zombie_arm_profile=zombie_arm_profile,
        g1_zombie_backward_policy=zombie_backward_policy,
        g1_zombie_motion_policy=zombie_motion_policy,
        g1_zombie_backward_speed_scale=zombie_backward_speed_scale,
        g1_zombie_backward_lean_rad=zombie_backward_lean_rad,
        g1_onnx_threads=onnx_threads, g1_planner_cpus=planner_cpus,
        g1_planner_rt_priority=0, execution_provider=provider)



def cuda_memory_status(provider):
    if provider != 'cuda' or platform.machine() != 'aarch64':
        return None
    # Check before MuJoCo compilation or G1 loading, leaving room for Tracker.
    rows=Path('/proc/meminfo').read_text().splitlines()
    available=int(next(row.split()[1] for row in rows if row.startswith('MemAvailable:')))/1024
    required=4096
    if available < required:
        raise RuntimeError(f'SOC1 G1 CUDA 初始化内存不足：可用 {available:.0f} MiB，需要至少 {required} MiB。'
                           '请先结束闲置的模型或重复 SONIC 会话，再重试。')
    return dict(available_mib=available,minimum_mib=required)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--port',type=int,default=5558)
    p.add_argument('--pose-transport',choices=('zmq','ros2'),default='zmq')
    p.add_argument('--pose-topic',default='/sonic/reference/pose')
    p.add_argument('--command-port',type=int,default=5553)
    p.add_argument('--pico-input', action='store_true', help='Use Pico planner_cmd input for mode 1')
    p.add_argument('--pico-hand-port',type=int)
    p.add_argument('--command-transport',choices=('zmq','ros2'),default='zmq')
    p.add_argument('--velocity-topic',default='/sonic/cmd_vel')
    p.add_argument('--cancel-action-service',default='/sonic/cancel_action')
    p.add_argument('--retreat-service',default='/sonic/brief_retreat')
    p.add_argument('--hit-service',default='/sonic/hit_reaction')
    p.add_argument('--replay-service',default='/sonic/replay_legs')
    p.add_argument('--gait-service',default='/sonic/set_gait')
    p.add_argument('--command-timeout',type=float,default=.6)
    p.add_argument('--velocity-source',default='')
    p.add_argument('--step-pause-seconds',type=float,default=0.)
    p.add_argument('--step-walk-seconds',type=float,default=.24)
    p.add_argument('--mode18-forward-clip',choices=('w3-3',),help='仅原 SONIC 仿真：先原地完成 W3-3 抬手，再用 mode1 行走；停车收手')
    p.add_argument('--navigation-velocity-topic',help='仅 W3-3 仿真：额外订阅 source=plan 的 ROS2 导航速度')
    p.add_argument('--pose-frame-id',default='world')
    p.add_argument('--provider',choices=('cpu','cuda'),default='cpu')
    p.add_argument('--planner-scheduling-probe',choices=('off','light','full'),default='off')
    p.add_argument('--g1-zombie-arm-profile',choices=('reach','wrist-only','original'),default='reach',
        help='运动姿态补偿选择；零速姿态资产不随此参数切换')
    p.add_argument('--g1-zombie-backward-policy',choices=('mode24','reach-walk'),default='mode24',
        help='mode24 原步态；reach-walk 保留 reach 上身、后退腿用慢走，低速规划下限 0.18 m/s；仅供 reach 测试')
    p.add_argument('--g1-zombie-motion-policy',choices=('legacy','reach-walk','reach-directional-walk'),default='legacy',
        help='reach-walk：前后 WALK；reach-directional-walk：后退/侧移 WALK、前进 mode24，保留 reach 手臂；legacy 沿用已有设置')
    p.add_argument('--g1-zombie-backward-speed-scale',type=float,default=1.,
        help='reach-walk 后退规划速度倍率 0.5～1.5；建议对照测试 1.25，实际速度由跟踪决定')
    p.add_argument('--g1-zombie-backward-lean-rad',type=float,default=0.,
        help='仅 reach-walk 后退额外后倾腰部角度，0～0.5 rad；建议先试 0.03')
    p.add_argument('--zombie-stance-drop-m',type=float,default=0.,help='仅本地仿真：mode24 运动骨盆降低 0～0.06 m')
    p.add_argument('--zombie-stance-widen-m',type=float,default=0.,help='仅本地仿真：mode24 运动双脚间距增加 0～0.08 m')
    p.add_argument('--zombie-torso-level',action='store_true',help='仅原 SONIC 本地仿真：mode24 躯干直立、肩线水平')
    p.add_argument('--zombie-leg-mode',type=int,choices=(1,18,24),default=24,
        help='仅原 SONIC 本地仿真：mode24 的下半身步态，1 慢走、18 Stealth 潜行半蹲或 24 原僵尸腿')
    stealth_arms=p.add_mutually_exclusive_group()
    stealth_arms.add_argument('--stealth-alternate-arms',action='store_true',
        help='仅原 SONIC 仿真（--mode 18）：屈肘约90°交替抬手、掌心朝下，腰俯仰默认0°；配合停顿时按步态同步')
    stealth_arms.add_argument('--stealth-single-arm',choices=('left','right'),
        help='仅原 SONIC 单手仿真（--mode 18）：mode24 僵尸腿，单手持续前平举、另一手下垂，固定扭腰 10°')
    p.add_argument('--waist-pitch-deg',type=float,default=None,
        help='交替抬手的腰部相对骨盆前后倾角，度；正前倾、负后仰，默认0，需 --stealth-alternate-arms')
    p.add_argument('--pelvis-pitch-deg',type=float,default=None,
        help='mode18 骨盆相对地面的俯仰目标，-10～10度；正前倾、负后仰，0为水平；不指定保留原参考')
    p.add_argument('--g1-onnx-threads',type=_positive_integer,default=4)
    p.add_argument('--g1-planner-cpus',type=_cpu_selection,
        help='仅 Planner 子进程 CPU 列表，如 5,6；不调整 ROS 发布进程或其他业务')
    p.add_argument('--g1-horizon-policy',choices=('natural','minimum'),
        default=os.environ.get('SONIC_G1_HORIZON_POLICY','natural'),
        help='minimum: 首次预测覆盖完整未来窗口；当前默认配置允许 48～64 帧')
    p.add_argument('--duration',type=float,default=0.)
    p.add_argument('--operator-state',type=Path)
    p.add_argument('--supermimic-bundle',type=Path,help='SuperMimic Tracker 专用资源与 20 ms 参考')
    p.add_argument('--operator-support',choices=('simulation','hardware'),default='simulation')
    p.add_argument('--offline',action='store_true')
    p.add_argument('--enable-brief-stop',action='store_true',help='J 后退请求；ROS在后退参考开始发布后计时0.2秒')
    p.add_argument('--enable-stumble',action='store_true',help='仅仿真：J 受击参考；W3-3 入口先停步再播放 R1-1 全身片段')
    p.add_argument('--enable-hit',action='store_true',help='ROS J 主动受击参考；沿用现有姿态发布接口')
    p.add_argument('--hit-strength',type=float,default=1.4,help='J受击强度0.25～3.0，默认1.4')
    p.add_argument('--hit-state',type=Path,help='仅仿真：提交受击胸腰动作给本地物理桥')
    p.add_argument('--enable-blocked-step',action='store_true',help='仅本地仿真：K 倒放0.3秒腿部参考')
    p.add_argument('--initial-heading-rad',type=float,default=None)
    p.add_argument('--estop-on-exit',action='store_true',help='独立 Planner 退出时通过 pose 发布软件急停')
    p.add_argument('--output',type=Path,required=True)
    add_mode_argument(p,allow_stealth=True);args=p.parse_args()
    pico_diagnostics = None
    if args.pico_input:
        if (args.command_transport != 'zmq' or args.pose_transport != 'zmq'
                or args.operator_state or args.mode != 1 or args.supermimic_bundle):
            p.error('Pico G1 input requires mode 1 and ZMQ')
        if args.operator_support == 'hardware' and not args.offline and (
                platform.machine() != 'aarch64' or os.environ.get('SONIC_PC2_LAUNCH') != '1'
                or not args.estop_on_exit):
            p.error('Pico hardware input requires the PC2 stack supervisor')
        from pico_g1_commands import PicoInputDiagnostics, decode_hands, translate

        pico_diagnostics = PicoInputDiagnostics()
        from gear_sonic.utils.teleop.x2_hand_retarget import (
            HAND_JOINT_LIMITS_LEFT_RAD, HAND_JOINT_LIMITS_RIGHT_RAD, grasp_command_from_ratio)
        hand_limits = np.asarray((HAND_JOINT_LIMITS_LEFT_RAD, HAND_JOINT_LIMITS_RIGHT_RAD))
        hand_current = np.asarray([grasp_command_from_ratio(side, 1.) for side in ('left', 'right')], dtype=np.float32)
        hand_target = hand_current.copy()
    hand_sub = debug_sub = None
    pico_soft_stop = False
    pico_ready = False
    pico_neutral = False
    pico_recovery_id = 0
    debug_at = -1.
    original_sim=(args.operator_support=='simulation' and not args.supermimic_bundle
                  and args.command_transport=='zmq' and args.pose_transport=='zmq')
    if not math.isfinite(args.step_pause_seconds) or not 0.<=args.step_pause_seconds<=5.4:
        p.error('--step-pause-seconds 必须为 0～5.4 秒')
    if not math.isfinite(args.step_walk_seconds) or not 0.<args.step_walk_seconds<=5.4:
        p.error('--step-walk-seconds 必须大于 0 且不超过 5.4 秒')
    if args.step_pause_seconds and not original_sim:
        p.error('Step rhythm requires the original SONIC local simulation and ZMQ transports')
    if args.mode==18 and not original_sim:
        p.error('Stealth mode18 requires the original SONIC local simulation and ZMQ transports')
    if args.mode18_forward_clip:
        if not original_sim or args.mode!=18:
            p.error('W3-3 requires mode18 in original SONIC local simulation')
        if (args.stealth_alternate_arms or args.stealth_single_arm or args.step_pause_seconds
                or args.waist_pitch_deg is not None or args.pelvis_pitch_deg is not None):
            p.error('W3-3 cannot combine with custom stealth arms, step pauses or waist/pelvis overrides')
        if args.hit_state:p.error('W3-3 R1-1 hit uses pose references only; remove --hit-state')
    if args.navigation_velocity_topic and (not args.mode18_forward_clip
            or not args.navigation_velocity_topic.startswith('/')):
        p.error('Navigation topic requires the W3-3 simulation and an absolute topic name')
    if args.stealth_alternate_arms and (not original_sim or args.mode!=18):
        p.error('Alternating stealth arms require --mode 18 in original SONIC local simulation')
    if args.stealth_single_arm and (not original_sim or args.mode!=18):
        p.error('Single stealth arm requires --mode 18 in original SONIC local simulation')
    if args.waist_pitch_deg is not None:
        if not math.isfinite(args.waist_pitch_deg):
            p.error('--waist-pitch-deg 必须为有限角度')
        if not args.stealth_alternate_arms:
            p.error('--waist-pitch-deg requires --stealth-alternate-arms')
    if args.pelvis_pitch_deg is not None:
        if not math.isfinite(args.pelvis_pitch_deg) or not -10.<=args.pelvis_pitch_deg<=10.:
            p.error('--pelvis-pitch-deg 必须为 -10～10 度')
        if not original_sim or args.mode!=18 or args.stealth_single_arm:
            p.error('--pelvis-pitch-deg requires native mode18 legs in original SONIC simulation')
    if (args.enable_blocked_step or args.enable_brief_stop) and args.command_transport!='ros2' and args.operator_support!='simulation':
        p.error('J/K actions require simulation keyboard or ROS2 commands')
    if args.enable_stumble and (args.command_transport!='zmq' or args.pose_transport!='zmq'
            or args.operator_support!='simulation' or args.enable_brief_stop):
        p.error('Stumble requires simulation ZMQ transports and cannot combine with brief retreat')
    if args.enable_hit and (args.command_transport!='ros2' or args.pose_transport!='ros2'
            or args.enable_stumble or args.enable_brief_stop or args.hit_state):
        p.error('ROS hit requires ROS2 command/pose transports and cannot combine with simulation motor playback or brief retreat')
    hit_enabled=args.enable_stumble or args.enable_hit
    if not math.isfinite(args.hit_strength) or not .25<=args.hit_strength<=3.:
        p.error('--hit-strength 必须为 0.25～3.0')
    for name,maximum in (('zombie_stance_drop_m',.06),('zombie_stance_widen_m',.08)):
        value=getattr(args,name)
        if not math.isfinite(value) or not 0.<=value<=maximum:
            p.error('--'+name.replace('_','-')+' 必须为 0～'+str(maximum)+' m')
    stance_enabled=bool(args.zombie_stance_drop_m or args.zombie_stance_widen_m)
    if stance_enabled and (args.operator_support!='simulation'
            or args.command_transport!='zmq' or args.pose_transport!='zmq'):
        p.error('Zombie stance adjustment requires local simulation and ZMQ transports')
    if args.zombie_torso_level and (args.operator_support!='simulation' or args.supermimic_bundle
            or args.command_transport!='zmq' or args.pose_transport!='zmq'):
        p.error('Upright zombie torso requires the original SONIC local simulation and ZMQ transports')
    if args.zombie_leg_mode!=24 and (args.operator_support!='simulation' or args.supermimic_bundle
            or args.command_transport!='zmq' or args.pose_transport!='zmq'):
        p.error(f'Mode{args.zombie_leg_mode} zombie legs require the original SONIC local simulation and ZMQ transports')
    if args.hit_state and not args.enable_stumble:p.error('--hit-state requires the simulation J action')
    if args.g1_zombie_backward_policy=='reach-walk' and args.g1_zombie_arm_profile!='reach':
        p.error('reach-walk 后退需要 --g1-zombie-arm-profile reach')
    if args.g1_zombie_motion_policy!='legacy' and args.g1_zombie_arm_profile!='reach':
        p.error('reach-walk 运动需要 --g1-zombie-arm-profile reach')
    if not math.isfinite(args.g1_zombie_backward_speed_scale) or not .5<=args.g1_zombie_backward_speed_scale<=1.5:
        p.error('--g1-zombie-backward-speed-scale 必须为 0.5～1.5')
    if (args.g1_zombie_backward_speed_scale!=1. and args.g1_zombie_backward_policy=='mode24'
            and args.g1_zombie_motion_policy=='legacy'):
        p.error('后退速度倍率需要 reach-walk 策略')
    if not math.isfinite(args.g1_zombie_backward_lean_rad) or not 0.<=args.g1_zombie_backward_lean_rad<=.5:
        p.error('--g1-zombie-backward-lean-rad 必须为 0～0.5')
    if (args.g1_zombie_backward_lean_rad!=0. and args.g1_zombie_backward_policy=='mode24'
            and args.g1_zombie_motion_policy=='legacy'):
        p.error('后退后倾需要 reach-walk 策略')
    if args.g1_planner_cpus is not None and args.g1_onnx_threads>len(args.g1_planner_cpus):
        p.error('--g1-onnx-threads 不得超过所选 Planner CPU 数')
    if args.pose_transport=='ros2' and not args.pose_topic.startswith('/'):p.error('姿态 topic 必须是绝对名称')
    if not math.isfinite(args.command_timeout) or not .1<=args.command_timeout<=2.:p.error('command timeout must be 0.1..2 seconds')
    dense_previous=None;dense_tick=None
    def encode_pose(reference,frame,estop=False):
        if args.supermimic_bundle:
            from supermimic_policy import dense_payload
            fields=dense_payload(reference,frame,estop=estop,
                previous=dense_previous if dense_tick is not None and frame==dense_tick+1 else None)
        else:fields=payload(reference,frame,estop=estop)
        if args.pico_input and hand_sub is not None:
            fields.update(left_hand_joints=hand_current[0], right_hand_joints=hand_current[1])
        return fields if args.pose_transport=='ros2' else pack_pose_message(fields,version=5)
    if args.g1_horizon_policy not in ('natural','minimum'):p.error('无效的 G1 horizon policy')
    if 'ros2' in (args.pose_transport,args.command_transport):
        try:
            from aimdk_msgs.msg import McSonicPoseRef
            if not hasattr(McSonicPoseRef(), 'header'):raise ImportError('missing MessageHeader')
            if args.command_transport=='ros2':
                from aimdk_msgs.msg import McLocomotionVelocity
                from aimdk_msgs.srv import SetGait
        except (ImportError, AttributeError) as exc:
            raise SystemExit('Rebuild/load aimdk_msgs Planner messages (McSonicPoseRef / SetGait) for this architecture: '+str(exc))
    if args.navigation_velocity_topic:
        try:from aimdk_msgs.msg import McLocomotionVelocity
        except ImportError as exc:
            raise SystemExit('Simulation navigation needs the bridge aimdk_msgs McLocomotionVelocity: '+str(exc))
    if 'zmq' in (args.pose_transport,args.command_transport):
        import zmq
    args.output.mkdir(parents=True,exist_ok=True)
    print('Planner horizon policy: '+args.g1_horizon_policy+
        ('; first prediction 48-64 valid frames' if args.g1_horizon_policy=='minimum' else '; original length selection'),flush=True)
    print('Planner zombie arm profile: '+args.g1_zombie_arm_profile+'; zero reference unchanged',flush=True)
    print('Planner zombie backward policy: '+args.g1_zombie_backward_policy,flush=True)
    print('Planner zombie motion policy: '+args.g1_zombie_motion_policy+
          '; backward speed scale='+str(args.g1_zombie_backward_speed_scale)+
          '; backward lean rad='+str(args.g1_zombie_backward_lean_rad),flush=True)
    try:
        memory_status=cuda_memory_status(args.provider)
    except RuntimeError as exc:
        (args.output/'planner_timing.json').write_text(json.dumps(dict(fault=str(exc)))+'\n')
        raise SystemExit(str(exc))
    if args.supermimic_bundle:
        if args.pose_transport!='zmq' or (args.operator_support=='hardware' and not args.operator_state and not args.offline):
            p.error('SuperMimic requires dense ZMQ references and a hardware operator-state gate')
        from supermimic_reference import preparation_files
        from supermimic_policy import load_bundle
        from supermimic_session import decode_command as decode_supermimic_command
        preparation_files(args.supermimic_bundle,args.output)
    else:
        preparation=[sys.executable,str(ROOT/'scripts/prepare_reference.py'),'--output',str(args.output)]
        if args.operator_state:preparation.append('--profile')
        subprocess.run(preparation,check=True,timeout=90)
    with np.load(args.output/'preparation.npz',allow_pickle=False) as data:
        bounds=data['bounds'].copy();zero_pose=data['zero_pose'].copy()
        if list(data['joint_names'])!=MUJOCO_JOINT_NAMES or bounds.shape!=(31,2) or zero_pose.shape!=(38,):
            raise RuntimeError('Preparation data layout mismatch')
    prepared=json.loads((args.output/'preparation.json').read_text())
    zero_metadata=prepared['zero_reference'];profile=prepared['operator_profile']
    if args.initial_heading_rad is not None:
        if not math.isfinite(args.initial_heading_rad):p.error('初始朝向必须为有限数')
        root=zero_pose.copy();root[3:7]=[math.cos(args.initial_heading_rad/2),0.,0.,math.sin(args.initial_heading_rad/2)]
        zero_pose=at_location(zero_pose,root)
    cmd=Command(motion_mode=args.mode,**({'max_forward_speed':1.5} if args.supermimic_bundle else {}))
    authored=authored_hit=None;authored_trace=[];authored_event_count=0
    if args.mode18_forward_clip:
        from sonic_authored_forward import AuthoredUpperBody
        authored=AuthoredUpperBody()
        for name,segment in authored.segments.items():
            if np.any(segment[:,7:]<bounds[:,0]-1e-5) or np.any(segment[:,7:]>bounds[:,1]+1e-5):
                raise ValueError(f'W3-3 {name} exceeds physical joint limits')
        print('W3-3 upper body: raise arms at rest -> native mode1 walking with held upper pose -> authored finish; root/legs and turning wait for startup',flush=True)
        if args.enable_stumble:
            from sonic_authored_hit import FullBodyHit
            authored_hit=FullBodyHit()
            if (np.any(authored_hit.reference[:,7:]<bounds[:,0]-1e-5)
                    or np.any(authored_hit.reference[:,7:]>bounds[:,1]+1e-5)):
                raise ValueError('R1-1 full-body reference exceeds physical joint limits')
            print(f'J-hit: R1-1 {authored_hit.source_start_seconds:.2f}-{authored_hit.source_end_seconds:.2f}s '
                  f'({authored_hit.source_seconds:.2f}s); stop walking, play full body, then prepare fresh mode1 locomotion',flush=True)
    worker=PlannerWorker();pub=commands=navigation=None;navigation_authority=None;stopped=False;clock=None
    recovery=AutoStopRecovery(args.output/'planner_status.json',async_status=True);restarter=WorkerRestarter()
    state_reader=None;hit_writer=None;stumble_action=0
    if args.hit_state:
        hit_writer=LatestJsonWriter(args.hit_state)
        hit_writer.submit(dict(active=False,event_id=0))
    reverse_history=ReverseHistory()
    initialize=dict(model=ROOT.parent/'models/planner_sonic.onnx',
        seed=1234,tracker_bounds=bounds,options=make_options(
            args.provider,args.g1_horizon_policy,args.g1_zombie_arm_profile,args.g1_zombie_backward_policy,
            args.g1_zombie_motion_policy,args.g1_zombie_backward_speed_scale,args.g1_onnx_threads,args.g1_planner_cpus,
            zombie_backward_lean_rad=args.g1_zombie_backward_lean_rad))
    initialize['options']['enable_blocked_step']=args.enable_blocked_step
    if authored:initialize['options']['simulation_w3_mode1_legs']=True
    if original_sim:
        initialize['options']['simulation_zombie_left_arm_relaxed']=True
        initialize['options']['simulation_g1_seed_arms_from_stand']=True
    if stance_enabled:
        initialize['options']['simulation_zombie_stance']=dict(
            drop_m=args.zombie_stance_drop_m,widen_m=args.zombie_stance_widen_m)
    if args.zombie_torso_level:initialize['options']['simulation_zombie_torso_level']=True
    if args.zombie_leg_mode!=24:initialize['options']['simulation_zombie_leg_mode']=args.zombie_leg_mode
    if args.stealth_alternate_arms:initialize['options']['simulation_stealth_alternate_arms']=True
    if args.stealth_single_arm:initialize['options']['simulation_stealth_single_arm']=args.stealth_single_arm
    if args.waist_pitch_deg is not None:
        initialize['options']['simulation_stealth_waist_pitch_deg']=args.waist_pitch_deg
    if args.pelvis_pitch_deg is not None:
        initialize['options']['simulation_stealth_pelvis_pitch_deg']=args.pelvis_pitch_deg
        print(f'Mode18 pelvis pitch target: {args.pelvis_pitch_deg:g}deg relative to ground; original foot targets through bounded IK',flush=True)
    if original_sim and not authored and (args.mode==18 or args.zombie_leg_mode==18):
        from sonic_stealth_stance import STEALTH_PELVIS_LIFT_M
        initialize['options']['simulation_stealth_pelvis_lift_m']=STEALTH_PELVIS_LIFT_M
    if args.step_pause_seconds:
        initialize['options']['simulation_step_rhythm']=dict(
            walk_seconds=args.step_walk_seconds,pause_seconds=args.step_pause_seconds)
    if args.supermimic_bundle:
        bundle=load_bundle(args.supermimic_bundle)
        workspace=Path(bundle['workspace']);reset=bundle['reset_config']
        initialize['options'].update(supermimic_bundle=args.supermimic_bundle,
            retarget_x2_xml=Path(bundle['mjcf']),retarget_x2_urdf=workspace/reset['urdf'],
            retarget_fps=30,retarget_max_nfev=65,g1_zombie_motion_policy='reach-directional-walk')
    if args.enable_stumble and not authored_hit:initialize['options']['enable_stumble']=True
    if args.enable_hit:initialize['options']['enable_hit']=True
    if hit_enabled:initialize['options']['hit_strength']=args.hit_strength
    def stop(*_):
        nonlocal stopped
        stopped=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    timing=[];mode_counts=Counter();source_counts=Counter();heading_events=[];reference_events=[];blocked_records=[]
    command_events=[dict(time=0.,vx=0.,vy=0.,yaw_rate=0.,selected_mode=args.mode,reason='startup')]
    fault=None;init=None;stationary=None;window=zero_pose[None,:].repeat(46,axis=0)
    try:
        init=worker.submit('initialize',**initialize).result(timeout=180)
        ort_info = init['metadata']['onnx_runtime']
        print(f'G1 PLANNER BACKEND: {args.provider}; active providers={ort_info["active_providers"]}', flush=True)
        init['stage_profiling_setup']=worker.submit('enable_stage_profiling',
            scheduling_probe=args.planner_scheduling_probe).result(timeout=30)
        print('Planner scheduling probe: '+args.planner_scheduling_probe,flush=True)
        planning_limits=init['metadata']['reference_limits']
        planning_lower=np.asarray(planning_limits['lower_rad']);planning_upper=np.asarray(planning_limits['upper_rad'])
        stationary=StationaryReferences(zero_pose,bounds,require_first_motion=True,
            hold_zombie_at_zero=args.operator_support=='simulation' and args.pose_transport=='zmq',
            relax_zombie_left_arm=original_sim)
        transition_velocity=np.array(planning_limits['velocity_rad_s'],dtype=np.float64,copy=True)
        arm_limiter=ArmReferenceLimiter(MUJOCO_JOINT_NAMES,max_speed=3. if authored else .8)
        arm_limiter.reset(zero_pose)
        transition_velocity[arm_limiter.indices-7]=np.minimum(
            transition_velocity[arm_limiter.indices-7],arm_limiter.step/.02)
        def seed_for_g1(pose):
            seed=pose.copy();seed[7:]=np.clip(seed[7:],planning_lower,planning_upper);return seed
        init['metadata']['worker_kind']='process'
        if authored_hit:
            init['metadata']['simulation_authored_hit']=dict(authored_hit.metadata,
                join_seconds=authored_hit.join_seconds,recovery_seconds=authored_hit.recovery_seconds,
                total_seconds=authored_hit.duration,full_body=True,locomotion_paused=True,
                resume_policy='fresh mode1 plan from final standing pose and current unexpired command')
        init.update(selected_mode=args.mode,mode_name=MODE_NAMES[args.mode],zero_reference=zero_metadata,
            startup_zero_policy=('ordinary stand until first successfully published G1 frame; then mode-aware reach hold'
                if stationary.hold_zombie_at_zero else 'startup standing pose at every stop; preserve current position and heading'),
            zombie_zero_reference=stationary.metadata,cuda_memory=memory_status,g1_horizon_policy=args.g1_horizon_policy,
            g1_zombie_arm_profile=args.g1_zombie_arm_profile,
            g1_zombie_backward_policy=args.g1_zombie_backward_policy)
        (args.output/'pipeline.json').write_text(json.dumps(init,indent=2,default=str)+'\n')
        np.savez(args.output/'zero_reference.npz',qpos=zero_pose,zombie_qpos=stationary.zombie)
        if args.operator_state:
            profile['simulation_support']=args.operator_support=='simulation'
            (args.output/'operator_profile.json').write_text(json.dumps(profile)+'\n')
        if args.offline:
            # Check the real movement path, while zero speed remains our own pose.
            moving=Command(vx=.1,motion_mode=args.mode)
            packet=worker.submit('prepare',context=seed_for_g1(zero_pose)[None,:].repeat(4,axis=0),
                command=moving).result(timeout=180)
            mode_counts.update(str(c['mode']) for c in packet.get('calls',[]))
            encoded=(encode_pose(packet['qpos'][:46],0) if args.supermimic_bundle else
                     pack_pose_message(payload(packet['qpos'][:46],0),version=5))
            np.savez(args.output/'reference.npz',qpos=packet['qpos'],window=packet['qpos'][:46])
            print(f'Own zero reference + G1 -> X2 IK -> wire OK: {packet["qpos"].shape}, {len(encoded)} bytes',flush=True)
            return
        ctx=zmq.Context.instance() if 'zmq' in (args.pose_transport,args.command_transport) else None
        if args.pose_transport=='ros2':
            from reference_pose_ros import RosPosePublisher
            pub=RosPosePublisher(args.pose_topic,args.pose_frame_id)
        else:
            pub=ctx.socket(zmq.PUB);pub.setsockopt(zmq.LINGER,0);pub.setsockopt(zmq.SNDHWM,2);pub.bind(f'tcp://{os.environ.get("SONIC_REFERENCE_BIND_HOST","127.0.0.1")}:{args.port}')
        if args.command_transport=='ros2':
            from planner_command_ros import RosCommandSubscriber
            commands=RosCommandSubscriber(args.velocity_topic,args.gait_service,args.mode,args.command_timeout,args.velocity_source,
                retreat_service=args.retreat_service if args.enable_brief_stop else None,
                replay_service=args.replay_service if args.enable_blocked_step else None,
                cancel_service=args.cancel_action_service if args.enable_brief_stop or args.enable_blocked_step or args.enable_hit else None,
                hit_service=args.hit_service if args.enable_hit else None)
        else:
            commands=ctx.socket(zmq.SUB if args.pico_input else zmq.PULL)
            commands.setsockopt(zmq.LINGER,0)
            if args.pico_input:
                commands.setsockopt(zmq.RCVHWM, 4)
                commands.setsockopt(zmq.SUBSCRIBE, b'planner_cmd')
            bind_host = '*' if args.pico_input and args.operator_support == 'hardware' else '127.0.0.1'
            commands.bind(f'tcp://{bind_host}:{args.command_port}')
            if args.pico_input and args.pico_hand_port:
                hand_sub = ctx.socket(zmq.SUB)
                hand_sub.setsockopt(zmq.LINGER, 0)
                hand_sub.setsockopt(zmq.RCVHWM, 4)
                hand_sub.setsockopt(zmq.SUBSCRIBE, b'hand_finger_cmd')
                hand_sub.bind(f'tcp://{bind_host}:{args.pico_hand_port}')
            if args.pico_input and args.operator_support == 'hardware':
                from gear_sonic.utils.pose_pipeline.wire import decode_x2_debug_fields
                debug_sub = ctx.socket(zmq.SUB)
                debug_sub.setsockopt(zmq.LINGER, 0)
                debug_sub.setsockopt(zmq.CONFLATE, 1)
                debug_sub.setsockopt(zmq.SUBSCRIBE, b'x2_debug')
                debug_sub.connect('tcp://127.0.0.1:5557')
        if args.navigation_velocity_topic:
            from simulation_navigation import NavigationAuthority,RosNavigationSubscriber
            navigation=RosNavigationSubscriber(args.navigation_velocity_topic,args.mode,args.command_timeout)
            navigation_authority=NavigationAuthority()
            print(f'W3-3 navigation: {args.navigation_velocity_topic}; source=plan; ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID","0")}; fresh navigation overrides keyboard heartbeat',flush=True)
        recovery.write(time.monotonic(),getattr(getattr(worker,'process',None),'pid',None))
        endpoint=args.pose_topic if args.pose_transport=='ros2' else f':{args.port}'
        command_endpoint=args.velocity_topic if args.command_transport=='ros2' else f':{args.command_port}'
        zero_policy='mode-aware' if stationary.hold_zombie_at_zero else 'startup standing'
        print(f'READY: {zero_policy} zero-speed reference; G1 {args.provider} -> X2 IK on motion; pose {args.pose_transport} {endpoint}; commands {command_endpoint}; selected_mode={args.mode}',flush=True)
        print(f'REFERENCE publication limits: auto X > {ReferenceClock.soft_gap*1000:.0f} ms; hard > 400 ms',flush=True)
        epoch=time.monotonic();tick=0;heading=yaw(zero_pose);last_time=0.;cmd_expiry=epoch
        clock=ReferenceClock(epoch,max_gap=.4)
        served_window=window.copy()
        if args.operator_state:state_reader=LatestJsonReader(args.operator_state)
        heading_event=0;heading_offset=0.;turn_cancel_event=0
        phase='ZERO';future=None;future_kind=None;future_cmd=None;previous_gate=False
        future_brief_event=None;packet_brief_event=None
        packet=None;boundary=None;motion_epoch=None;motion_tick=None;motion_id=0;pending_mode=None
        blocked_event=0;blocked_pending=False;blocked_busy=False;blocked_from_rest=False;blocked_records=[];blocked_history=None
        brief_event=0;brief_waiting=False;brief_resume=False
        stumble_event=0;stumble_pending=None;stumble_busy=False;stumble_finished_at=None;stumble_started=0;stumble_action=0
        stumble_heading=heading
        authored_hit_resuming=False
        authored_start_pose=None
        hit_stop_start=hit_stop_target=None;hit_stop_at=hit_stop_seconds=0.
        def hit_motion_allowed():
            # ROS J permits commanded turning, while lateral input cancels it.
            # Simulation also supports mode18 without changing its gait.
            if authored_hit:
                return cmd.motion_mode==18 and cmd.vx>=-1e-6 and abs(cmd.vy)<1e-6
            allowed_modes=(24,) if args.enable_hit else (18,24)
            return (cmd.motion_mode in allowed_modes and cmd.vx>.05 and
                ((cmd.vy==0.) if args.enable_hit else
                 (abs(cmd.vy)<.05 and abs(cmd.yaw_rate)<.05)))
        return_start=return_target=None;return_at=return_duration=0.
        entry_start=entry_seed=None;entry_at=0.;entry_seconds=0.
        def event(kind,**values):
            reference_events.append(dict(time=tick*.02,event=kind,phase=phase,**values))
            print('REFERENCE '+kind+' '+str(values),flush=True)
            if hit_enabled:
                notice={
                    'stumble_requested':'已接收，等待动作衔接。',
                    'stumble_started':'受击动作开始。',
                    'stumble_reference_finished':'动作完成，可以再次按 J。',
                    'stumble_cancelled':'动作已取消。',
                }.get(kind)
                if kind=='stumble_ignored':
                    notice=('动作尚未结束，本次 J 未叠加。' if values.get('reason')=='action busy' else
                            ('本次 J 未执行：请在 W3-3 mode18 站立或前进时触发，不能侧移或后退。'
                             if authored_hit else '本次 J 未执行：请在 mode24 向前行走且无侧移时触发；允许转向。'
                             if args.enable_hit else '本次 J 未执行：请在 mode18 或 mode24 直线前进时触发。'))
                if notice:print(f'[J] {values.get("event_id",stumble_action)} '+notice,flush=True)
        def request_stumble(raw_event):
            nonlocal stumble_event,stumble_pending,stumble_action,stumble_busy,stumble_heading
            trigger=validate_event(raw_event)
            if trigger<=stumble_event:return
            # Check the current velocity authority, including when navigation
            # suppresses a keyboard packet's velocity fields but carries J.
            can_request=(phase in ('G1','ZERO') if authored_hit else phase=='G1')
            if (can_request and hit_motion_allowed() and not blocked_busy and not stumble_busy):
                stumble_pending=stumble_action=trigger;stumble_busy=True;stumble_heading=heading
                event('stumble_requested',event_id=trigger)
            else:event('stumble_ignored',event_id=trigger,
                reason='action busy' if blocked_busy or stumble_busy else
                    ('need W3-3 mode18 standing or forward without lateral velocity' if authored_hit else
                     'need forward mode24 walking without lateral velocity' if args.enable_hit else
                     'need straight forward mode18/24 walking'))
            stumble_event=trigger
        def record_blocked(value):
            clip_path=args.output/f'blocked_step_{len(blocked_records)+1:03d}.npz'
            import threading
            threading.Thread(target=np.savez_compressed,args=(clip_path,),
                kwargs=dict(qpos=value['qpos'].copy(),metadata=json.dumps(value['one_shot'])),
                daemon=True).start()
            blocked_records.append(dict(time=now,path=str(clip_path),**value['one_shot']))
            event('blocked_step_started',front_foot=value['one_shot']['front_foot'],from_rest=blocked_from_rest)
        recovery_probe_at=None;recovery_seed=None
        def automatic_x(reason,now,*,anchor=None,force_return=False):
            nonlocal cmd,heading,heading_offset,phase,return_start,return_target,return_at,return_duration
            nonlocal blocked_pending,blocked_busy,blocked_from_rest
            nonlocal stumble_pending,stumble_busy,stumble_finished_at
            nonlocal authored_hit_resuming
            blocked_pending=blocked_busy=blocked_from_rest=False
            stumble_pending=None;stumble_busy=False;stumble_finished_at=None
            if hit_writer:hit_writer.submit(dict(active=False,event_id=stumble_action))
            if authored:authored.cancel()
            if authored_hit:authored_hit.cancel()
            authored_hit_resuming=False
            if recovery.active and not force_return:return
            recovery.enter(time.monotonic(),reason)
            cmd=stopped_command(cmd);heading=yaw(window[0]);heading_offset=0.
            return_start=(window[0] if anchor is None else anchor).copy();return_start[arm_limiter.indices]=arm_limiter.current
            return_target=stationary.target(cmd.motion_mode,return_start,enabled=False)
            return_at=now;return_duration=transition_seconds(return_start,return_target,transition_velocity)
            phase='RETURN'
            event('planner_auto_x',reason=str(reason),seconds=return_duration,recovery_id=recovery.recovery_id)
            print('[planner] 自动 X 回零；控制继续；等待规划恢复。'+str(reason),flush=True)


        def recover_publication(wall,where):
            nonlocal tick,due,now,window,future_kind,publication_recovered
            gap=clock.send_gap(wall)
            tick,due=clock.select(wall);now=tick*.02
            reason=f'Reference publication delayed {gap*1000:.1f} ms at {where}; auto X'
            # Tracker Sample() holds the latest current slot while no packet
            # arrives. Join the LAST SENT pose, not an unsent/expired frame.
            automatic_x(reason,now,anchor=served_window[0],force_return=True)
            if future_kind=='recovery_check':future_kind='cancelled_recovery_check'
            window=blend_window(return_start,return_target,0.,return_duration)
            clock.publication_recoveries.append(dict(time=wall,tick=tick,gap_ms=gap*1000,where=where,
                                                      recovery_id=recovery.recovery_id))
            publication_recovered=True

        def check_packet(value):
            if not isinstance(value,dict):raise PlannerUnavailable('Planner returned no reference packet')
            q=np.asarray(value.get('qpos'))
            if (q.ndim!=2 or q.shape[1]!=38 or len(q)<73
                    or not np.issubdtype(q.dtype,np.number) or not np.isfinite(q).all()):
                raise PlannerUnavailable('Planner reference does not cover a finite full future window')
            if (not all(isinstance(value.get(key),(int,float)) and math.isfinite(value[key])
                        for key in ('start','next_update','received_at'))
                    or abs(value['next_update']-value['start']-.54)>1e-7
                    or np.max(abs(np.linalg.norm(q[:,3:7],axis=1)-1.))>.01):
                raise PlannerUnavailable('Planner reference has invalid boundaries')
            scales=value.get('arm_reference_speed_scale')
            if scales is not None:
                scales=np.asarray(scales)
                if (scales.shape!=(len(q),) or not np.issubdtype(scales.dtype,np.number)
                        or not np.isfinite(scales).all() or np.any((scales<0.)|(scales>1.))):
                    raise PlannerUnavailable('Planner arm clock has invalid speed scales')
            return value

        event('own_zero',source=zero_metadata['source'])
        while not stopped:
            time.sleep(max(0.,clock.due-time.monotonic()))
            if stopped:break
            wall=time.monotonic();publication_recovered=False;tick,due=clock.select(wall);now=tick*.02
            cancel_blocked=False
            if args.duration>0 and now>=args.duration:break
            if clock.send_gap(wall)>clock.soft_gap+1e-9:recover_publication(wall,'wake')
            state=state_reader.snapshot(wall) if state_reader else {}
            if state_reader and previous_gate and not state:
                automatic_x('Operator status background read stale; auto X',now)
            # Preparation has a joint pose and gravity tilt, but no world heading.
            # Follow measured startup yaw only before handing control to the user.
            if phase=='ZERO' and state.get('phase') in (1,2,3) and 'root' in state:
                root=np.asarray(state['root'],dtype=np.float64)
                if root.shape!=(7,) or not np.isfinite(root).all() or abs(np.linalg.norm(root[3:7])-1.)>.01:
                    raise ValueError('Invalid operator startup root')
                aligned=stationary.target(cmd.motion_mode,root,enabled=False)
                if abs(wrapped(yaw(aligned)-heading))>1e-3:
                    event('startup_heading',heading_rad=yaw(aligned))
                zero_pose=aligned
                window=zero_pose[None,:].repeat(46,axis=0)
                heading=yaw(zero_pose)
            gate_open=not args.operator_state or state.get('phase')==4
            if debug_sub is not None:
                if debug_sub.poll(0):
                    fields = decode_x2_debug_fields(debug_sub.recv(), ('ramp_alpha', 'in_safe_idle', 'in_recover', 'tilt_trip', 'dry_run', 'wb_engaged')) or {}
                    pico_ready = (fields.get('ramp_alpha', [0.])[0] >= .999
                                  and fields.get('in_safe_idle', [1])[0] == 0
                                  and fields.get('in_recover', [1])[0] == 0
                                  and fields.get('tilt_trip', [1])[0] == 0
                                  and fields.get('dry_run', [1])[0] == 0
                                  and fields.get('wb_engaged', [1])[0] == 0)
                    debug_at = wall
                gate_open = pico_ready and wall - debug_at < .25
                if not gate_open:
                    pico_neutral = False
            if args.pico_input and (recovery.active or pico_recovery_id != recovery.recovery_id):
                pico_neutral = False
            if gate_open and not previous_gate:event('operator_active',monotonic_time=wall)
            previous_gate=gate_open
            if (phase not in ('HIT_STOP','AUTHORED_HIT','RAISE_ARMS')
                    and not (authored and phase=='PREPARING')):
                heading+=cmd.yaw_rate*(now-last_time)
            last_time=now
            if restarter.result is not None:
                worker,new_init=restarter.result;init=new_init;restarter.result=None;future=None;future_kind=None
                recovery.record(wall,'worker_restarted',worker_pid=worker.process.pid)
                event('planner_worker_restarted',worker_pid=worker.process.pid)
            try:worker.check()
            except Exception as exc:
                automatic_x(exc,now)
                restarter.start(worker,PlannerWorker,initialize,wall,planning_limits,
                    scheduling_probe=args.planner_scheduling_probe)
            if recovery.active:
                cmd=stopped_command(cmd);heading=yaw(window[0])
            ros_message=None
            navigation_message=None
            if navigation:
                navigation.inbox.set_ready(gate_open and not recovery.active,recovery.recovery_id)
                navigation_message,navigation_mode=navigation.inbox.take()
                if navigation_message is not None:navigation_message['mode']=navigation_mode
            if args.command_transport=='ros2':
                commands.inbox.set_ready(gate_open and not recovery.active,recovery.recovery_id)
                if args.enable_hit:commands.inbox.set_hit_state(phase=='G1',stumble_busy or blocked_busy)
                ros_message,selected_mode=commands.inbox.take()
                cmd=replace(cmd,motion_mode=selected_mode)
            # Bound command work even if a sender continuously fills the queue.
            for _ in range(32):
                from_navigation=navigation_message is not None
                if from_navigation:
                    message=navigation_message;navigation_message=None
                    if not navigation_authority.navigation(message,wall):continue
                elif args.command_transport=='ros2':
                    if ros_message is None:break
                    message=ros_message;ros_message=None
                else:
                    if not commands.poll(0):break
                    if args.pico_input:
                        message=translate(commands.recv_multipart(), time.time(),
                            now_mono=time.monotonic(),diagnostics=pico_diagnostics)
                        if message is None:continue
                        if message.get('estop') is True:
                            pico_diagnostics.applied()
                            stopped=True;break
                        if message.get('soft_stop'):
                            pico_soft_stop = True
                            pico_neutral = False
                        elif message['pico_stop']:
                            if message.get('deadman_released') and gate_open and not recovery.active:
                                pico_soft_stop = False
                                pico_neutral = True
                                pico_recovery_id = recovery.recovery_id
                        elif (pico_soft_stop or (debug_sub is not None and not pico_neutral)
                              or pico_recovery_id != recovery.recovery_id):
                            pico_diagnostics.block('soft_stop' if pico_soft_stop else 'release_left_trigger')
                            continue
                        # Only a fresh trigger release AFTER recovery can adopt
                        # the new epoch; buffered/held motion cannot auto-resume.
                        message['planner_recovery_id'] = pico_recovery_id
                    else:
                        message=commands.recv_json()
                    if (navigation_authority is not None and
                            not navigation_authority.keyboard(message,wall,turn_cancel_event)):
                        if (authored_hit and gate_open and recovery.allows(message)
                                and 'stumble_event' in message):
                            try:request_stumble(message['stumble_event'])
                            except (ValueError,TypeError,OverflowError) as exc:
                                print('Rejected J event: '+str(exc),flush=True)
                        continue
                if args.estop_on_exit and message.get('estop') is True:
                    stopped=True;break
                if not gate_open or not recovery.allows(message):
                    if args.pico_input and not from_navigation:
                        pico_diagnostics.block('wait_tracker_ready' if not gate_open else 'planner_recovery')
                    continue
                try:
                    incoming=(dict(message,ttl=max(.1,message['ttl']))
                        if args.command_transport=='ros2' or from_navigation else message)
                    if args.supermimic_bundle:
                        candidate,ttl=decode_supermimic_command(incoming,cmd)
                    else:
                        keyboard_command = (args.operator_state is not None
                            and args.command_transport == 'zmq' and not from_navigation)
                        yaw_limit = KEYBOARD_MAX_YAW_RATE if keyboard_command else 0.8
                        candidate,ttl=decode_command(incoming,cmd,allow_stealth=original_sim,
                            max_yaw_rate=yaw_limit)
                    if args.command_transport=='ros2' or from_navigation:ttl=message['ttl']
                    h_event=message.get('heading_event',heading_event)
                    offset=float(message.get('heading_offset',heading_offset))
                    cancel=message.get('turn_cancel_event',turn_cancel_event)
                    if not isinstance(h_event,int) or not isinstance(cancel,int) or not math.isfinite(offset):
                        raise ValueError('invalid heading command')
                    if h_event!=heading_event or cancel!=turn_cancel_event:
                        if cancel!=turn_cancel_event:
                            heading=yaw(window[0]);heading_offset=0.;cancel_blocked=True
                        heading+=offset-heading_offset
                        heading_events.append(dict(time=now,event=h_event,cancel_event=cancel,offset=offset,heading=heading))
                        heading_offset=offset;heading_event=h_event;turn_cancel_event=cancel
                    if candidate!=cmd:
                        command_events.append(dict(time=now,vx=candidate.vx,vy=candidate.vy,yaw_rate=candidate.yaw_rate,
                            selected_mode=candidate.motion_mode,reason='command'))
                        print(f'COMMAND selected_mode={candidate.motion_mode} vx={candidate.vx:.2f} vy={candidate.vy:.2f} yaw={candidate.yaw_rate:.2f}',flush=True)
                    if args.enable_brief_stop:
                        pulse=validate_event(message.get('brief_stop_event',brief_event))
                        active=message.get('brief_stop_active',False)
                        if type(active) is not bool:raise ValueError('invalid brief_stop_active')
                        if pulse>brief_event:
                            brief_event=pulse;brief_waiting=active;brief_resume=active
                            if active:event('brief_stop_requested',event_id=pulse)
                        elif pulse==brief_event and brief_waiting and not active:
                            brief_waiting=False;brief_resume=True
                            # Do not serve the already queued negative plan for another
                            # full 0.54s after the 0.2s published-reference interval.
                            if args.command_transport=='ros2':cancel_blocked=True
                            event('brief_resume_requested',event_id=pulse,
                                  reason=message.get('brief_stop_end_reason',''))
                    if args.pico_input and message['pico_stop']:
                        heading=yaw(window[0])
                    cmd=candidate;cmd_expiry=wall+ttl
                    if args.pico_input and not from_navigation:
                        pico_diagnostics.applied()
                    if hit_enabled:
                        request_stumble(message.get('stumble_event',stumble_event))
                    if args.enable_blocked_step:
                        trigger=validate_event(message.get('blocked_step_event',blocked_event))
                        if trigger>blocked_event:
                            at_rest=(phase=='ZERO' and future is None and
                                     max(abs(cmd.vx),abs(cmd.vy),abs(cmd.yaw_rate))<1e-6)
                            if ((at_rest or (phase=='G1' and cmd.vx>.05)) and cmd.motion_mode==24 and abs(cmd.vy)<.05
                                    and abs(cmd.yaw_rate)<.05 and abs(wrapped(heading-yaw(window[0])))<math.radians(5.)
                                    and not blocked_busy and not stumble_busy and reverse_history.snapshot() is not None):
                                blocked_pending=blocked_busy=True
                                blocked_from_rest=at_rest
                                blocked_history=reverse_history.snapshot()
                                event('blocked_step_requested',event_id=trigger,from_rest=at_rest)
                            else:event('blocked_step_ignored',reason='need 0.3s forward history, mode24 standing/straight forward, and idle action')
                            blocked_event=trigger
                except (ValueError,TypeError,OverflowError) as exc:
                    if args.pico_input and not from_navigation:
                        pico_diagnostics.block('invalid_command')
                    else:
                        print('Rejected command: '+str(exc),flush=True)
            if stopped:break
            if not gate_open or wall>=cmd_expiry:
                candidate=stopped_command(cmd)
                if candidate!=cmd:
                    command_events.append(dict(time=now,vx=0.,vy=0.,yaw_rate=0.,selected_mode=cmd.motion_mode,reason='command_timeout'))
                cmd=candidate
                if args.command_transport=='ros2' or args.pico_input:heading=yaw(window[0])
            explicit_motion=any(abs(float(getattr(cmd,k)))>1e-6 for k in ('vx','vy','yaw_rate'))
            heading_error=wrapped(heading-yaw(window[0]))
            wants_motion=gate_open and not recovery.active and (explicit_motion or abs(heading_error)>math.radians(3.))
            if authored_hit_resuming and not wants_motion:
                authored_hit_resuming=False
                if authored and authored.active:authored.release_from(served_window[0],now)

            # Cancel the whole outstanding action before consuming a result.
            # ROS J follows turning commands; the simulation motor overlay
            # retains its heading-change guard. Stops/sideways still cancel.
            if stumble_busy and (not hit_motion_allowed() or
                    (not args.enable_hit and not authored_hit
                     and abs(wrapped(heading-stumble_heading))>=math.radians(5.))):
                cancel_blocked=True

            # A stop immediately cancels reference authority of any pending plan.
            # The one worker may finish it, but no cancelled output is served.
            authored_hard_stop=(authored is not None and authored.active
                and (not gate_open or wall>=cmd_expiry or recovery.active))
            if (phase in ('G1','BLOCKED_STEP','BLOCK_PREPARING','RAISE_ARMS') and (
                    (not wants_motion and not blocked_from_rest) or cancel_blocked
                    or (phase=='RAISE_ARMS' and not authored.accepts(cmd,heading_error=heading_error))
                    or not gate_open or wall>=cmd_expiry)) or (
                    phase in ('HIT_STOP','AUTHORED_HIT') and
                    (cancel_blocked or not gate_open or wall>=cmd_expiry)) or authored_hard_stop:
                if authored_hard_stop:
                    authored.cancel()
                    event('authored_forward_cancelled',reason='command timeout, gate closed or planner recovery')
                if authored_hit and (authored_hit.active or stumble_pending is not None):
                    if authored and not authored_hard_stop:authored.release_from(window[0],now)
                    authored_hit.cancel()
                if phase=='RAISE_ARMS' and authored.active:
                    authored.release_from(served_window[0],now)
                    event('authored_departure_cancelled',reason='stop or direction changed before arms were ready')
                authored_hit_resuming=False
                blocked_pending=blocked_busy=blocked_from_rest=False
                if stumble_busy:event('stumble_cancelled',event_id=stumble_action,
                    reason='stop, lateral velocity or mode changed' if args.enable_hit else 'stop, direction or mode changed')
                stumble_pending=None;stumble_busy=False;stumble_finished_at=None
                if hit_writer:hit_writer.submit(dict(active=False,event_id=stumble_action))
                return_start=window[0].copy()
                return_start[arm_limiter.indices]=arm_limiter.current
                return_target=stationary.target(cmd.motion_mode,return_start,enabled=gate_open and not recovery.active)
                return_at=now;return_duration=transition_seconds(return_start,return_target,transition_velocity)
                heading=yaw(return_start);phase='RETURN'
                window=blend_window(return_start,return_target,0.,return_duration)
                event('return_to_own_zero',seconds=return_duration,motion_id=motion_id,
                      target_source=stationary.source(return_target),
                      max_joint_delta_rad=float(np.max(np.abs(return_start[7:]-return_target[7:]))))
            if (authored_hit and stumble_pending is not None and phase in ('G1','ZERO')
                    and gate_open and not recovery.active and wall<cmd_expiry and not cancel_blocked):
                hit_stop_start=served_window[0].copy()
                hit_stop_start[arm_limiter.indices]=arm_limiter.current
                hit_stop_target=stationary.target(cmd.motion_mode,hit_stop_start,enabled=False)
                # Settle the native walking legs before entering a whole-body
                # action; keep the currently served upper pose through braking.
                hit_stop_target[19:]=hit_stop_start[19:]
                hit_stop_at=now
                hit_stop_seconds=transition_seconds(hit_stop_start,hit_stop_target,transition_velocity)
                phase='HIT_STOP';authored_hit_resuming=False
                event('authored_hit_stopping',event_id=stumble_pending,seconds=hit_stop_seconds)
            if phase=='PREPARING' and (not wants_motion or
                    (authored and authored.active and not authored.accepts(cmd,heading_error=heading_error))):
                if authored and authored.active:authored.release_from(served_window[0],now)
                return_start=window[0].copy()
                return_start[arm_limiter.indices]=arm_limiter.current
                return_target=stationary.target(cmd.motion_mode,return_start,enabled=gate_open and not recovery.active)
                return_at=now;return_duration=transition_seconds(return_start,return_target,transition_velocity)
                phase='RETURN';window=blend_window(return_start,return_target,0.,return_duration)
                event('cancelled_start')
            if phase in ('ZERO','RETURN','HIT_STOP','AUTHORED_HIT','RAISE_ARMS') and future is not None and future.done():
                kind=future_kind;completed=future;future=None;future_kind=None;future_brief_event=None
                try:
                    discarded=planner_call(completed.result)
                    mode_counts.update(str(c['mode']) for c in discarded.get('calls',[]))
                    if kind=='recovery_check':
                        check_packet(discarded)
                        if np.max(abs(discarded['qpos'][0]-recovery_seed))>1e-6:
                            raise PlannerUnavailable('Recovery check lost the zero-pose anchor')
                        elapsed=discarded.get('future_ready_at',discarded.get('received_at',wall))-recovery_probe_at
                        if recovery.probe_succeeded(wall,elapsed):
                            event('planner_recovery_ready',recovery_id=recovery.recovery_id)
                            print('[planner] 规划已恢复；保持站立，请重新按移动键。',flush=True)
                    else:event('discarded_result',plan_kind=kind,recovery_id=recovery.recovery_id)
                except PlannerUnavailable as exc:
                    if recovery.active:recovery.probe_failed(wall,exc)
                    else:automatic_x(exc,now)
            if args.enable_brief_stop and brief_resume:
                if not gate_open or recovery.active or wall>=cmd_expiry or not wants_motion:
                    brief_resume=False
                elif phase=='RETURN' and future is None:
                    zero_pose=blend_window(return_start,return_target,now-return_at,return_duration)[0].copy()
                    zero_pose[arm_limiter.indices]=arm_limiter.current
                    window=zero_pose[None,:].repeat(46,axis=0);phase='ZERO';brief_resume=False
                    event(('brief_retreat_preparing' if args.command_transport=='ros2' else 'brief_pulse_started')
                          if brief_waiting else 'brief_stop_resumed')
                elif phase in ('ZERO','PREPARING','G1'):
                    brief_resume=False
            # A mode RPC at rest must also change the held pose. Retarget from
            # the last served pose, including when a previous return is ongoing.
            # Recovery and pre-activation preparation retain the ordinary stand.
            if phase in ('ZERO','RETURN') and not wants_motion:
                anchor=window[0] if phase=='ZERO' else return_start
                target=stationary.target(cmd.motion_mode,anchor,enabled=gate_open and not recovery.active)
                old_target=zero_pose if phase=='ZERO' else return_target
                if np.max(np.abs(target[7:]-old_target[7:]))>1e-9:
                    return_start=window[0].copy()
                    return_start[arm_limiter.indices]=arm_limiter.current
                    return_target=stationary.target(cmd.motion_mode,return_start,enabled=gate_open and not recovery.active)
                    return_at=now;return_duration=transition_seconds(return_start,return_target,transition_velocity)
                    phase='RETURN'
                    event('zero_pose_transition',selected_mode=cmd.motion_mode,
                          target_source=stationary.source(return_target),seconds=return_duration)
            if phase=='RETURN':
                window=blend_window(return_start,return_target,now-return_at,return_duration)
                if now-return_at>=return_duration-1e-8 and np.max(
                        np.abs(arm_limiter.current-return_target[arm_limiter.indices]))<=arm_limiter.step:
                    zero_pose=return_target.copy();phase='ZERO';window=zero_pose[None,:].repeat(46,axis=0)
                    event(stationary.source(zero_pose),motion_id=motion_id)
            try:
                if phase=='HIT_STOP':
                    window=blend_window(hit_stop_start,hit_stop_target,now-hit_stop_at,hit_stop_seconds)
                    if now-hit_stop_at>=hit_stop_seconds-1e-8 and future is None:
                        authored_hit.start(now,window[0],stumble_pending)
                        stumble_pending=None;phase='AUTHORED_HIT'
                if phase=='AUTHORED_HIT':
                    window=authored_hit.window(now)
                    if authored_hit.finished:
                        zero_pose=authored_hit.final_pose.copy()
                        window=zero_pose[None,:].repeat(46,axis=0)
                        heading=yaw(zero_pose);phase='ZERO'
                        authored_hit_resuming=bool(authored and authored.active and wants_motion)
                        if authored and authored.active and not wants_motion:authored.release_from(zero_pose,now)
                        event('authored_hit_rejoining',event_id=authored_hit.event_id,
                              resume_motion=bool(wants_motion))
                if phase in ('ZERO','RAISE_ARMS'):
                    arms_ready=False
                    if phase=='RAISE_ARMS':
                        window=authored_start_pose[None,:].repeat(46,axis=0)
                        # Check the last actually published arm pose, not the
                        # speculative future window or just the clip clock.
                        arms_ready=(authored.phase=='LOOP' and np.max(abs(
                            arm_limiter.current-authored.local_pose[arm_limiter.indices]))<1e-5)
                        if arms_ready:
                            window=served_window[0][None,:].repeat(46,axis=0)
                            event('authored_arms_ready',lower_body_mode=1)
                    else:window=zero_pose[None,:].repeat(46,axis=0)
                    if blocked_pending and blocked_from_rest and future is None:
                        anchor=window[0].copy();anchor[arm_limiter.indices]=arm_limiter.current
                        future=planner_call(worker.submit,'blocked_step',boundary=0.,anchor=anchor,previous=anchor.copy(),history=blocked_history)
                        future_kind='blocked_step';blocked_pending=False;phase='BLOCK_PREPARING'
                    elif (wants_motion and future is None and authored
                            and authored.accepts(cmd,heading_error=heading_error)
                            and not authored_hit_resuming and not arms_ready):
                        if phase!='RAISE_ARMS':
                            authored_start_pose=served_window[0].copy()
                            authored_start_pose[arm_limiter.indices]=arm_limiter.current
                            authored.start(now,authored_start_pose);authored_event_count=0
                            window=authored_start_pose[None,:].repeat(46,axis=0)
                            phase='RAISE_ARMS'
                            event('authored_forward_started',clip=args.mode18_forward_clip,motion_id=motion_id,
                                  lower_body_mode=1,scope='upper body only; raise at rest before departure')
                    elif wants_motion and future is None:
                        # Seed every start from the exact pose currently served.
                        rate = float(np.clip(cmd.yaw_rate + heading_error*3., -cmd.max_yaw_rate, cmd.max_yaw_rate))
                        effective=replace(cmd,yaw_rate=rate,mode_override=cmd.mode)
                        entry_start=window[0].copy()
                        entry_start[arm_limiter.indices]=arm_limiter.current
                        entry_seed=seed_for_g1(entry_start);entry_at=now
                        entry_seconds=transition_seconds(entry_start,entry_seed,transition_velocity,minimum=.20)
                        future=planner_call(worker.submit,'prepare',context=entry_seed[None,:].repeat(4,axis=0),command=effective)
                        future_kind='prepare';future_cmd=cmd;phase='PREPARING'
                        future_brief_event=brief_event if brief_waiting and cmd.vx<0 else None
                        event('preparing_motion',selected_mode=cmd.motion_mode,seconds=entry_seconds)
                if phase=='BLOCK_PREPARING' and future.done():
                    packet=check_packet(planner_call(future.result));future=None;future_kind=None
                    if np.max(abs(packet['qpos'][0]-window[0]))>1e-6:
                        raise PlannerUnavailable('Standing blocked step lost the served boundary anchor')
                    motion_epoch=due;motion_tick=tick;phase='BLOCKED_STEP'
                    record_blocked(packet)
                if phase=='PREPARING':
                    window=blend_window(entry_start,entry_seed,now-entry_at,entry_seconds)
                    if future.done() and now-entry_at>=entry_seconds-1e-8 and np.max(
                            np.abs(arm_limiter.current-entry_seed[arm_limiter.indices]))<=arm_limiter.step:
                        prepared_brief_event=future_brief_event;future_brief_event=None
                        prepared=check_packet(planner_call(future.result));future=None;future_kind=None
                        mode_counts.update(str(c['mode']) for c in prepared.get('calls',[]))
                        if (args.enable_brief_stop and wants_motion and
                                (future_cmd.vx*cmd.vx<0 or
                                 (args.command_transport=='ros2' and prepared_brief_event is not None
                                  and (not brief_waiting or prepared_brief_event!=brief_event)))):
                            entry_start=window[0].copy();entry_start[arm_limiter.indices]=arm_limiter.current
                            entry_seed=seed_for_g1(entry_start);entry_at=now
                            entry_seconds=transition_seconds(entry_start,entry_seed,transition_velocity,minimum=.20)
                            future=planner_call(worker.submit,'prepare',context=entry_seed[None,:].repeat(4,axis=0),
                                command=replace(cmd,yaw_rate=0.,mode_override=cmd.mode))
                            future_kind='prepare';future_cmd=cmd
                            future_brief_event=brief_event if brief_waiting and cmd.vx<0 else None
                            event('discarded_direction_start')
                        elif not wants_motion or future_cmd.motion_mode!=cmd.motion_mode:
                            return_start=window[0].copy()
                            return_start[arm_limiter.indices]=arm_limiter.current
                            return_target=stationary.target(cmd.motion_mode,return_start,enabled=gate_open and not recovery.active)
                            return_at=now;return_duration=transition_seconds(
                                return_start,return_target,transition_velocity)
                            phase='RETURN';window=blend_window(return_start,return_target,0.,return_duration)
                            event('discarded_start',seconds=return_duration)
                        else:
                            if np.max(abs(prepared['qpos'][0]-window[0]))>1e-6:
                                raise PlannerUnavailable('G1 start lost the served boundary anchor')
                            motion_arm_start=window[0,arm_limiter.indices].copy()
                            prepared['qpos']=smooth_arm_motion_start(
                                prepared['qpos'],window[0],MUJOCO_JOINT_NAMES)
                            packet=prepared;boundary=float(packet['next_update']);motion_epoch=due;motion_tick=tick;motion_id+=1
                            packet_brief_event=prepared_brief_event
                            phase='G1';event('g1_motion',motion_id=motion_id,selected_mode=cmd.motion_mode)
                if phase=='G1':
                    # Pose time and frame_index advance together after skipped slots.
                    motion_time=(tick-motion_tick)*.02
                    if motion_time+1e-8>=boundary:
                        if future is None or not future.done():raise PlannerUnavailable(f'G1/IK missed replan boundary at {boundary:.2f}s')
                        applied_brief_event=future_brief_event;future_brief_event=None
                        new=check_packet(planner_call(future.result));future=None;future_kind=None
                        if abs(new['start']-boundary)>1e-8 or new['received_at']>motion_epoch+boundary:
                            raise PlannerUnavailable('Late/wrong-boundary G1 reference refused')
                        packet=new
                        packet_brief_event=applied_brief_event
                        if new.get('one_shot'):
                            phase='BLOCKED_STEP'
                            record_blocked(new)
                        if boundary<1.4 and not new.get('one_shot'):
                            arm_rest=packet['qpos'][0].copy()
                            arm_rest[arm_limiter.indices]=motion_arm_start
                            packet['qpos']=smooth_arm_motion_start(
                                packet['qpos'],arm_rest,MUJOCO_JOINT_NAMES,
                                elapsed=boundary)
                        used=[c['mode'] for c in new.get('calls',[])];mode_counts.update(str(mode) for mode in used)
                        timing.append(dict({k:new.get(k) for k in ('start','compute_seconds','submitted_at','received_at')},
                            selected_mode=pending_mode,planner_modes=used,motion_id=motion_id))
                        boundary=float(packet['next_update'])
                    idx=round((motion_time-packet['start'])*50)
                    if idx<0 or idx+46>len(packet['qpos']):
                        raise PlannerUnavailable('G1 reference no longer covers the full future window')
                    window=packet['qpos'][idx:idx+46]
                    if phase=='G1' and future is None and motion_time>=boundary-G1DeployPipeline.lead_seconds-1e-8:
                        if blocked_pending and (cmd.vx<=.05 or abs(cmd.vy)>=.05 or cmd.motion_mode!=24 or abs(cmd.yaw_rate)>=.05):
                            blocked_pending=blocked_busy=False
                            event('blocked_step_cancelled',reason='command changed before generation')
                        if blocked_pending:
                            index=round((boundary-packet['start'])*50)
                            future=planner_call(worker.submit,'blocked_step',boundary=boundary,
                                anchor=packet['qpos'][index].copy(),previous=packet['qpos'][index-1].copy(),history=blocked_history)
                            blocked_pending=False;future_kind='blocked_step'
                            future_brief_event=None
                        else:
                            stumble_request={}
                            if stumble_pending is not None and not authored_hit:
                                if hit_motion_allowed():
                                    stumble_request['stumble_event']=stumble_pending
                                else:
                                    stumble_busy=False
                                    event('stumble_cancelled',event_id=stumble_pending,reason='command changed before generation')
                                stumble_pending=None
                            future=planner_call(worker.submit,'plan',boundary=boundary,command=cmd,source_start=packet['start'],
                                heading=heading+cmd.yaw_rate*(boundary-motion_time),**stumble_request)
                            future_kind='plan'
                            future_brief_event=brief_event if brief_waiting and cmd.vx<0 else None
                        pending_mode=cmd.motion_mode
                if phase=='BLOCKED_STEP':
                    elapsed=(tick-motion_tick)*.02-packet['start']
                    index=round(elapsed*50)
                    window=packet['qpos'][index:index+46]
                    if len(window)!=46:raise PlannerUnavailable('Blocked-step future window exhausted')
                    if elapsed>=packet['one_shot']['duration']-1e-8:
                        entry_start=window[0].copy()
                        entry_start[arm_limiter.indices]=arm_limiter.current
                        if wants_motion:
                            entry_seed=seed_for_g1(entry_start);entry_at=now
                            entry_seconds=transition_seconds(entry_start,entry_seed,transition_velocity,minimum=.20)
                            effective=replace(cmd,yaw_rate=0.,mode_override=cmd.mode)
                            future=planner_call(worker.submit,'prepare',context=entry_seed[None,:].repeat(4,axis=0),command=effective)
                            future_kind='prepare';future_cmd=cmd;phase='PREPARING'
                        else:
                            return_start=entry_start.copy()
                            return_target=stationary.target(cmd.motion_mode,return_start)
                            return_at=now;return_duration=transition_seconds(return_start,return_target,transition_velocity)
                            phase='RETURN'
                        blocked_busy=False;blocked_from_rest=False
                        heading=yaw(entry_start)
                        event('blocked_step_finished')
            except PlannerUnavailable as exc:
                automatic_x(exc,now)
                window=blend_window(return_start,return_target,now-return_at,return_duration)
            if (recovery.active and phase=='ZERO' and future is None
                    and not restarter.busy and wall>=recovery.retry_at):
                try:
                    worker.check()
                    recovery_seed=seed_for_g1(zero_pose)
                    recovery_probe_at=time.monotonic()
                    future=worker.submit('prepare',context=recovery_seed[None,:].repeat(4,axis=0),
                        command=replace(stopped_command(cmd),vx=.1))
                    future_kind='recovery_check';recovery.state='checking'
                except Exception as exc:recovery.probe_failed(wall,exc)
            recovery.write(wall,getattr(getattr(worker,'process',None),'pid',None))
            source=('r1_1_'+authored_hit.phase.lower() if phase=='AUTHORED_HIT' else
                'hit_stop' if phase=='HIT_STOP' else
                'standing_arm_raise' if phase=='RAISE_ARMS' else
                'blocked_step' if phase=='BLOCKED_STEP' else 'g1' if phase=='G1' else 'zero_return' if phase=='RETURN' else 'motion_entry' if phase=='PREPARING' else stationary.source(zero_pose))
            native_lower=window[0,:19].copy() if authored else None
            if authored and authored.active and phase=='PREPARING':
                # Keep the raised pose/clock fixed while the worker prepares
                # its first plan from the exact published boundary anchor.
                authored.last_time=now
            if authored_hit_resuming and phase=='G1':
                authored_hit_resuming=False
                if authored and authored.active:authored.last_time=now
                event('authored_hit_walking_resumed',event_id=authored_hit.event_id)
            if authored and phase not in ('HIT_STOP','AUTHORED_HIT','PREPARING') and not authored_hit_resuming:
                if (phase=='G1' and authored.accepts(cmd,heading_error=heading_error) and not authored.active
                        and gate_open and not recovery.active):
                    anchor=served_window[0].copy();anchor[arm_limiter.indices]=arm_limiter.current
                    authored.start(now,anchor);authored_event_count=0
                    event('authored_forward_started',clip=args.mode18_forward_clip,motion_id=motion_id,
                          lower_body_mode=1,scope='upper body only')
                if authored.active:
                    window=authored.apply(window,now,
                        forward=phase in ('RAISE_ARMS','G1') and authored.accepts(cmd,heading_error=heading_error),
                        target_heading=heading,yaw_rate=cmd.yaw_rate)
                    source='w3_3_'+authored.phase.lower()+'+'+source
                    for change in authored.events[authored_event_count:]:
                        event('authored_'+change['event'],loop_count=change.get('loop_count',0))
                    authored_event_count=len(authored.events)
                    if authored.finished:event('authored_forward_finished',motion_id=motion_id)
            source_counts[source]+=1
            arm_speed_scale=(packet.get('arm_reference_speed_scale') if phase=='G1' else None)
            if arm_speed_scale is not None:arm_speed_scale=arm_speed_scale[idx:idx+46]
            window=arm_limiter.preview(window,speed_scale=arm_speed_scale)
            if hand_sub is not None:
                for _ in range(8):
                    if not hand_sub.poll(0):break
                    angles = decode_hands(hand_sub.recv_multipart(), time.time(),
                        now_mono=time.monotonic(),diagnostics=pico_diagnostics)
                    if angles is not None and not pico_soft_stop:
                        hand_target[:] = np.clip(angles, hand_limits[..., 0], hand_limits[..., 1])
                if not pico_soft_stop:
                    hand_current[:] += np.clip(hand_target - hand_current, -.15, .15)
            encoded=encode_pose(window,tick,estop=state.get('phase')==5)
            sending=time.monotonic()
            if (clock.send_gap(sending)>clock.soft_gap+1e-9 and not publication_recovered) or sending-due>clock.soft_gap+1e-9:
                recover_publication(sending,'before_send')
                window=arm_limiter.preview(window)
                encoded=encode_pose(window,tick,estop=state.get('phase')==5)
            clock.check_send(time.monotonic(),tick)
            if args.pose_transport=='ros2':pub.send(encoded)
            else:pub.send(encoded,flags=zmq.NOBLOCK)
            clock.committed(time.monotonic(),tick)
            if args.supermimic_bundle:dense_previous=window[0].copy();dense_tick=tick
            if (authored_hit and authored_hit.active and authored_hit.event_id>stumble_started):
                stumble_started=authored_hit.event_id
                stumble_finished_at=authored_hit.start_time+authored_hit.duration
                event('stumble_started',event_id=stumble_started,clip='R1-1 first half',
                    seconds=authored_hit.duration,source_seconds=authored_hit.source_seconds,
                    source_start_seconds=authored_hit.source_start_seconds,source_end_seconds=authored_hit.source_end_seconds,
                    join_seconds=authored_hit.join_seconds,recovery_seconds=authored_hit.recovery_seconds,
                    full_body=True,locomotion_paused=True,root_and_legs_preserved=False)
            if (hit_enabled and not authored_hit and phase=='G1'
                    and packet.get('stumble',{}).get('event_id',0)>stumble_started):
                clip=packet['stumble'];stumble_started=clip['event_id']
                stumble_finished_at=now+max(0.,clip['duration']-(motion_time-packet['start']))
                event('stumble_started',event_id=stumble_started,side=clip['side'],seconds=clip['duration'],
                      strength=clip.get('strength',args.hit_strength),
                      peak_delay_seconds=clip['peak_delay_seconds'],joint_delta_max_rad=clip['joint_delta_max_rad'])
                if hit_writer:
                    hit_writer.submit(dict(active=True,event_id=stumble_started,
                        start_monotonic=motion_epoch+packet['start'],duration=clip['duration'],fps=50.,
                        waist_reference=packet['qpos'][:,19:22].tolist()))
            if stumble_finished_at is not None and now>=stumble_finished_at-1e-8:
                event('stumble_reference_finished',event_id=stumble_started)
                stumble_busy=False;stumble_finished_at=None
                if hit_writer:hit_writer.submit(dict(active=False,event_id=stumble_action))
            if (args.command_transport=='ros2' and phase=='G1' and packet_brief_event is not None
                    and commands.inbox.retreat_reference_started(packet_brief_event)):
                event('brief_retreat_reference_started',event_id=packet_brief_event,
                      seconds=commands.inbox.pulse_seconds)
            if args.enable_blocked_step:
                reverse_history.record(window[0],tick,phase=='G1' and cmd.motion_mode==24
                    and cmd.vx>.05 and abs(cmd.vy)<.05 and abs(cmd.yaw_rate)<.05)
            if phase in ('G1','BLOCKED_STEP') and not stationary.motion_started:
                stationary.motion_committed()
                event('motion_zero_enabled',zero_source=stationary.source(
                    stationary.target(cmd.motion_mode,window[0])))
            served_window=window.copy()
            if authored:authored_trace.append((now,window[0].copy(),source,
                window[0,:19].copy() if publication_recovered else native_lower,
                authored_hit.phase if authored_hit else 'IDLE',authored_hit.event_id if authored_hit else 0,phase))
            arm_limiter.current=window[0,arm_limiter.indices].copy()
            if pico_diagnostics is not None:
                pico_diagnostics.log(time.monotonic(),gate_open=gate_open,
                    neutral_ready=(debug_sub is None or pico_neutral) and pico_recovery_id==recovery.recovery_id,
                    soft_stop=pico_soft_stop,recovering=recovery.active)
            if tick%250==0:print(f'{now:7.2f}s 50 Hz reference; source={source}; vx={cmd.vx:.2f} vy={cmd.vy:.2f}; selected_mode={cmd.motion_mode}',flush=True)
    except BaseException as exc:
        fault=f'{type(exc).__name__}: {exc}'
        if pub is not None:
            for _ in range(5):pub.send(encode_pose(window,0,estop=True));time.sleep(.02)
        raise
    finally:
        if hit_writer:hit_writer.submit(dict(active=False,event_id=stumble_action))
        if args.estop_on_exit and not args.offline and pub is not None and not fault:
            for _ in range(5):
                pub.send(encode_pose(window,tick,estop=True));time.sleep(.02)
        report=dict(fault=fault,command_transport=args.command_transport,velocity_topic=args.velocity_topic if args.command_transport=='ros2' else None,pose_transport=args.pose_transport,pose_topic=args.pose_topic if args.pose_transport=='ros2' else None,g1_horizon_policy=args.g1_horizon_policy,replans=timing,planner_worker='process',publisher_pid=__import__('os').getpid(),
            planner_metadata=init.get('metadata') if init else None,
            planner_scheduling_probe=args.planner_scheduling_probe,
            planner_scheduling_setup=init.get('stage_profiling_setup') if init else None,
            publisher_timing=clock.report() if clock else None,
            publisher_status_io=recovery.io_status(),
            operator_status_io=state_reader.status() if state_reader else None,
            simulation_hit_io=hit_writer.status() if hit_writer else None,
            diagnostics=worker.stage_diagnostics(),planner_mode_counts=dict(mode_counts),
            planner_recovery=dict(recovery_id=recovery.recovery_id,state=recovery.state,events=recovery.events),
            pico_input=pico_diagnostics.snapshot() if pico_diagnostics is not None else None,
            command_events=command_events,heading_events=heading_events,reference_events=reference_events,
            blocked_step_replays=blocked_records,
            reference_source_counts=dict(source_counts),zero_reference=zero_metadata,
            zombie_zero_reference=stationary.metadata if stationary else None)
        (args.output/'planner_timing.json').write_text(json.dumps(report,indent=2,default=str)+'\n')
        if authored_trace:
            np.savez_compressed(args.output/'authored_forward_trace.npz',
                time=np.asarray([row[0] for row in authored_trace]),
                qpos=np.asarray([row[1] for row in authored_trace]),
                source=np.asarray([row[2] for row in authored_trace]),
                native_lower_qpos=np.asarray([row[3] for row in authored_trace]),
                hit_phase=np.asarray([row[4] for row in authored_trace]),
                hit_event_id=np.asarray([row[5] for row in authored_trace]),
                reference_phase=np.asarray([row[6] for row in authored_trace]))
        recovery.close()
        if state_reader:state_reader.close()
        if hit_writer:hit_writer.close()
        restarter.close()
        worker.close(grace_seconds=2.)
        if pub:pub.close()
        if commands:commands.close()
        if hand_sub is not None:hand_sub.close()
        if debug_sub is not None:debug_sub.close()
        if navigation:navigation.close()


if __name__=='__main__':main()


