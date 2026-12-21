"""Shared single-terminal supervisor; the selected Tracker owns the command bus."""
from pathlib import Path
import datetime
import errno
import json
import math
import os
import platform
import select
import shlex
import signal
import subprocess
import sys
import termios
import time
import tty
import uuid
from g1_modes import KEYBOARD_MAX_YAW_RATE, KEY_MODES
from planner_pause_test import PlannerPauseTest
from brief_stop import BriefStop
from sonic_session_lock import replace_session

KEYBOARD_TURN_HELP = f'左/右累计调整转向角速度 ±0.1 rad/s（限幅 ±{KEYBOARD_MAX_YAW_RATE:g} rad/s），松键保持'

HELP=f'''Enter 第一次：准备站姿；显示 interpolation done 后，再按 Enter 接管。
W/S：前进速度 ±0.1 m/s（-0.3～1.0）；A/D：侧向速度 ±0.1 m/s（-0.8～0.8）。
Q/E：{KEYBOARD_TURN_HELP}；1/2/3/Z：慢走/走路/跑步/僵尸步态。
Planner 超时：自动 X 回零，恢复后重新按移动键；控制持续运行。
X：速度归零并取消转向，继续控制；空格 / Esc / Backspace / Ctrl-C：阻尼并退出。
P：测试暂停 Planner 计算 2 秒后自动恢复；仅 ACTIVE 生效，重复按不延长。
J：仿真中立即发送vx=-0.3m/s，持续0.2秒后恢复原速度；重复按不延长，X或新移动键取消恢复。
K：倒放最近0.3秒已发布的腿部参考；先直行采集，停车后可复用；X取消。
?：显示按键说明。所有按键都在本终端操作。'''

def update_motion(values,key,*,heading_turn=False):
    result=values.copy()
    changes={'w':('vx',.1,-.3,1.),'s':('vx',-.1,-.3,1.),
        'a':('vy',.1,-.8,.8),'d':('vy',-.1,-.8,.8)}
    if key in changes:
        field,delta,low,high=changes[key]
        result[field]=round(min(high,max(low,result[field]+delta)),6)
    elif key in KEY_MODES:result['mode']=KEY_MODES[key]
    elif key in 'qe':
        if heading_turn:
            result.update(heading_event=result['heading_event']+1,
                heading_offset=result['heading_offset']+math.pi/12*(1 if key=='q' else -1))
        else:
            result['yaw_rate']=round(min(KEYBOARD_MAX_YAW_RATE,max(-KEYBOARD_MAX_YAW_RATE,result.get('yaw_rate',0.)+(.1 if key=='q' else -.1))),6)
    elif key=='k':result['blocked_step_event']=result.get('blocked_step_event',0)+1
    elif key=='x':
        result.update(vx=0.,vy=0.,yaw_rate=0.,heading_event=result['heading_event']+1,
            heading_offset=0.,turn_cancel_event=result['turn_cancel_event']+1)
    return result

def stop_sim_child_group(child):
    for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        if child.poll() is not None:
            return True
        try:
            os.killpg(child.pid, sig)
        except ProcessLookupError:
            pass
        try:
            child.wait(timeout=timeout)
            return True
        except subprocess.TimeoutExpired:
            continue
    return False


def reclaim_orphans(root, ports, *, prefix, direct_hardware):
    """Recover only detached sessions belonging to this SONIC operator."""
    logs = (root / 'logs').resolve()
    proc_root = Path('/proc')
    orphans = {}
    for proc in proc_root.iterdir():
        if not proc.name.isdecimal():
            continue
        pid = int(proc.name)
        try:
            if proc.stat().st_uid != os.getuid() or os.getsid(pid) != pid:
                continue
            status = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
            argv = [os.fsdecode(arg) for arg in (proc / 'cmdline').read_bytes().rstrip(b'\0').split(b'\0')]
            if '--operator-state' in argv:
                state = Path(argv[argv.index('--operator-state') + 1])
                if state.name != 'operator_state.json':
                    continue
            elif direct_hardware and '--ready' in argv:
                ready = Path(argv[argv.index('--ready') + 1])
                if ready.name != 'writer_guard_ready.json':
                    continue
                state = ready.parent / 'operator_state.json'
            else:
                continue
            if state.parent.parent != logs or not state.parent.name.startswith(prefix):
                continue
            parent = int(status[1])
            # Desktop sessions can be adopted by the per-user systemd subreaper.
            if parent != 1 and (proc_root / str(parent) / 'comm').read_text().strip() != 'systemd':
                continue
            launch = json.loads((state.parent / 'launch.json').read_text())
            if launch.get('direct_hardware') is not direct_hardware:
                continue
            commands = dict(launch['commands'])
            planner = commands['planner']
            if planner[planner.index('--port') + 1] != str(ports[0]) or planner[planner.index('--command-port') + 1] != str(ports[2]):
                continue
            allowed = ('planner', 'guard', 'tracker') if direct_hardware else ('planner', 'bridge', 'tracker')
            name = next((name for name, cmd in commands.items() if name in allowed and (
                    argv == cmd or (cmd[0] == str(root.parents[1] / 'bin/python') and argv[1:] == cmd[1:]))), None)
            if name is None:
                continue
            fd = os.pidfd_open(pid)
            try:
                current = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
                if current[19] == status[19]:
                    orphans[fd] = (pid, name, state.parent)
            finally:
                if fd not in orphans:
                    os.close(fd)
        except (OSError, ValueError, KeyError, IndexError, TypeError):
            continue
    try:
        # Hardware Tracker owns the command bus: request damping and wait for
        # it BEFORE stopping its Planner or guard. Never force-kill a hardware
        # Tracker whose safe exit has not completed.
        if direct_hardware:
            trackers = {fd for fd, (_, name, _) in orphans.items() if name == 'tracker'}
            for fd in trackers:
                pid, _, log = orphans[fd]
                print(f'请求旧实机 Tracker PID {pid} 阻尼退出', flush=True)
                (log / 'stop.request').touch()
            deadline = time.monotonic() + 20.
            while trackers and (remaining := deadline - time.monotonic()) > 0:
                ready, _, _ = select.select(list(trackers), [], [], remaining)
                trackers.difference_update(ready)
            if trackers:
                raise SystemExit('旧实机 Tracker 未完成退出；请现场检查阻尼及关节控制权，未启动新会话。')
        pending = {fd for fd, (_, name, _) in orphans.items() if not direct_hardware or name != 'tracker'}
        for fd in pending:
            pid, name, _ = orphans[fd]
            print(f'回收上一次键盘会话的残留 {name} PID {pid}', flush=True)
            try:
                signal.pidfd_send_signal(fd, signal.SIGTERM)
            except ProcessLookupError:
                pass
        for sig, timeout in ((None, 8. if direct_hardware else 3.), (signal.SIGKILL, 2.)):
            if sig is not None:
                for fd in pending:
                    try:
                        signal.pidfd_send_signal(fd, sig)
                    except ProcessLookupError:
                        pass
            deadline = time.monotonic() + timeout
            while pending and (remaining := deadline - time.monotonic()) > 0:
                ready, _, _ = select.select(list(pending), [], [], remaining)
                pending.difference_update(ready)
            if not pending:
                break
        if pending:
            raise SystemExit('旧键盘会话未完全退出，未启动新会话。')
    finally:
        for fd in orphans:
            os.close(fd)


def run(args,root,py,environment,tracker_args,sim=True,ports=None,tracker_binary=None):
    if args.plan:
        return _run(args,root,py,environment,tracker_args,sim,ports,tracker_binary)
    lock = root / 'logs/.keyboard-sim.lock' if sim else root.parents[1] / 'logs/.hardware-control.lock'
    with replace_session(lock):
        return _run(args,root,py,environment,tracker_args,sim,ports,tracker_binary)


def _run(args,root,py,environment,tracker_args,sim,ports,tracker_binary):
    supermimic=getattr(args,'tracker','sonic')=='supermimic'
    jijia=getattr(args,'mode_jijia',False)
    jijia_bundle=None
    if sim:
        slope=getattr(args,'terrain_slope_deg',0.)
        if not math.isfinite(slope) or abs(slope)>=90.:
            raise SystemExit('Terrain slope must be finite and between -90 and 90 degrees')
    if jijia:
        if supermimic or (not sim and not getattr(args,'own_tracker',False)):
            raise SystemExit('mode-jijia 需要原 SONIC 仿真或 SOC1 --own-tracker 入口')
        if sim and not math.isfinite(getattr(args,'jijia_06_torso_yaw_deg',5.)):
            raise SystemExit('06 torso yaw must be finite')
        from sonic_jijia import JijiaBundle
        jijia_bundle=JijiaBundle(args.jijia_bundle,require_tracker=sim,
            first_j=getattr(args,'jijia_first_j','retreat' if sim else 'second-j-legs'),
            **({'walk_profile':args.jijia_walk_profile} if
               getattr(args,'jijia_walk_profile','original')!='original' else {}))
    bundle=None
    motion_update=update_motion
    if supermimic:
        # Bundle selection imports MuJoCo in the parent, before child env applies.
        if not sim:os.environ['MUJOCO_GL']='disable'
        from supermimic_session import bundle_for,update_motion as sm_update
        bundle=bundle_for(args,root)
        motion_update=lambda values,key:sm_update(values,key,
            lambda values,key:update_motion(values,key,heading_turn=True))
    pose_port,debug_port,command_port=ports or ((17558,17557,17553) if sim else (5558,5557,5553))
    provider=args.planner_provider or ('cpu' if sim else 'cuda')
    stamp_format = ('sim_' if sim else 'real_') + '%Y%m%d_%H%M%S_%f'
    log=(getattr(args,'output',None) if jijia and not sim else None) or root/'logs'/datetime.datetime.now().strftime(stamp_format)
    state_path=log/'operator_state.json';profile=log/'planner/operator_profile.json'
    planner=[str(py),str(root/'scripts/g1_reference_stream.py'),'--port',str(pose_port),'--command-port',str(command_port),
        '--provider',provider,'--mode',str(args.mode),'--output',str(log/'planner'),
        '--operator-state',str(state_path),'--operator-support','simulation' if sim else 'hardware']
    stealth_hit_default=(sim and not supermimic and args.mode==18
                         and getattr(args,'stealth_alternate_arms',False))
    authored_hit_default=(sim and not supermimic and args.mode==18
                          and bool(getattr(args,'mode18_forward_clip',None)))
    stumble_enabled=sim and (getattr(args,'j_stumble',False) or stealth_hit_default or authored_hit_default)
    hit_strength=getattr(args,'j_hit_strength',1.4)
    hit_help=('J：先停步，再播放 R1-1 全身动作（含腿部），结束后恢复 W3-3 上半身和 mode1 行走；重复按不叠加，X取消。'
              if authored_hit_default else
              'J：随机向左后或右后扭腰、后仰，同时双肘短暂弯曲；腿部沿用原步态，仅mode18/24直线前进时有效，重复按不叠加。')
    help_text=('\n'.join(hit_help if line.startswith('J：') else line for line in HELP.splitlines())
               if stumble_enabled else HELP)
    if supermimic:
        help_text=help_text.replace(KEYBOARD_TURN_HELP,
                                    '目标朝向左/右增加 15°')
    if jijia:
        help_text=('Enter 第一次准备站姿，准备完成后第二次 Enter 接管。\n'
            'W/S：增加/减少前进输入；Q/E：左右转向15°；X：停车并取消当前流程。\n'
            '前进：01前半（5.28秒）→循环03右；J1：02→循环03左；J2：07→循环06；J3：07→零速站姿。\n'
            '动作衔接期间重复J忽略；第三次J结束后保持零速站姿，先归零再前进可从01重来。\n'
            '按所选参考节奏播放，前进速度只作启停；空格 / Esc / Backspace / Ctrl-C 阻尼退出。')
        def motion_update(values,key):
            if key in 'ad123zk':return values
            result=update_motion(values,key,heading_turn=True)
            if key=='s':result['vx']=max(0.,result['vx'])
            return result
        if not sim:
            from jijia_tracker_session import HELP_JIJIA,update_motion as jijia_update
            help_text=HELP_JIJIA;motion_update=jijia_update
            if getattr(args,'no_navigation',False):
                help_text=help_text.replace('导航：plan 优先，plan 超时后接受遥控器等其他来源；J 服务允许转向、禁止侧移。',
                                           '当前为纯键盘控制：W/S、Q/E、J、X；不接收导航速度。')
    if sim:
        planner+=['--enable-stumble' if stumble_enabled else '--enable-brief-stop','--enable-blocked-step']
        leg_mode=24 if supermimic else (getattr(args,'zombie_leg_mode',None) or 24)
        stance_drop=getattr(args,'zombie_stance_drop_m',None)
        stance_widen=getattr(args,'zombie_stance_widen_m',None)
        if stance_drop is None:stance_drop=.03 if leg_mode==24 else 0.
        if stance_widen is None:stance_widen=.04 if leg_mode==24 else 0.
        planner+=['--zombie-stance-drop-m',str(stance_drop),'--zombie-stance-widen-m',str(stance_widen)]
        if not supermimic:planner+=['--zombie-leg-mode',str(leg_mode)]
        if getattr(args,'stealth_alternate_arms',False):planner+=['--stealth-alternate-arms']
        if getattr(args,'stealth_single_arm',None):planner+=['--stealth-single-arm',args.stealth_single_arm]
        if getattr(args,'waist_pitch_deg',None) is not None:
            planner+=['--waist-pitch-deg',str(args.waist_pitch_deg)]
        if getattr(args,'pelvis_pitch_deg',None) is not None:
            planner+=['--pelvis-pitch-deg',str(args.pelvis_pitch_deg)]
        if getattr(args,'mode18_forward_clip',None):
            planner+=['--mode18-forward-clip',args.mode18_forward_clip]
        if getattr(args,'navigation_velocity_topic',None):
            planner+=['--navigation-velocity-topic',args.navigation_velocity_topic]
        if getattr(args,'step_pause_seconds',0.):
            planner+=['--step-pause-seconds',str(args.step_pause_seconds),
                      '--step-walk-seconds',str(args.step_walk_seconds)]
        torso_level=not supermimic and getattr(args,'zombie_torso_level',False)
        if torso_level:planner+=['--zombie-torso-level']
        if stumble_enabled and not authored_hit_default:
            planner+=['--hit-state',str(log/'planner/hit_state.json'),
                      '--hit-strength',str(hit_strength)]
        zombie_arm_profile=getattr(args,'g1_zombie_arm_profile','reach')
        zombie_backward_policy=getattr(args,'g1_zombie_backward_policy','mode24')
        zombie_motion_policy=getattr(args,'g1_zombie_motion_policy','legacy')
        if supermimic:zombie_motion_policy='reach-directional-walk'
        zombie_backward_speed_scale=getattr(args,'g1_zombie_backward_speed_scale',1.)
        zombie_backward_lean_rad=getattr(args,'g1_zombie_backward_lean_rad',0.)
        planner+=['--g1-zombie-arm-profile',zombie_arm_profile,
                  '--g1-zombie-backward-policy',zombie_backward_policy,
                  '--g1-zombie-motion-policy',zombie_motion_policy,
                  '--g1-zombie-backward-speed-scale',str(zombie_backward_speed_scale),
                  '--g1-zombie-backward-lean-rad',str(zombie_backward_lean_rad),
                  '--g1-onnx-threads',str(getattr(args,'g1_onnx_threads',4))]
        if getattr(args,'g1_planner_cpus',None) is not None:
            planner+=['--g1-planner-cpus',','.join(map(str,args.g1_planner_cpus))]
    if not sim:
        # The real route used to drop these CLI scheduling options silently.
        planner+=['--g1-onnx-threads',str(getattr(args,'g1_onnx_threads',4))]
        if getattr(args,'g1_planner_cpus',None) is not None:
            planner+=['--g1-planner-cpus',','.join(map(str,args.g1_planner_cpus))]
    if supermimic:
        planner+=['--supermimic-bundle',str(bundle)]
        if not sim:planner+=['--g1-zombie-motion-policy','reach-directional-walk']
        help_text=help_text.replace('（-0.3～1.0）','（-0.5～1.5）').replace('（-0.8～0.8）','（普通 ±0.8，僵尸 ±0.4）')
    if jijia and sim:
        planner=[str(py),str(root/'scripts/jijia_reference_stream.py'),
            '--bundle',str(jijia_bundle.path),'--port',str(pose_port),'--command-port',str(command_port),
            '--output',str(log/'planner'),'--operator-state',str(state_path),
            '--join-seconds',str(args.jijia_transition_seconds),
            '--loop-join-seconds',str(args.jijia_loop_join_seconds),'--hit-service',args.hit_service,
            '--first-j',jijia_bundle.first_j,'--walk-profile',jijia_bundle.walk_profile,
            '--walk06-torso-yaw-deg',str(getattr(args,'jijia_06_torso_yaw_deg',5.))]
        if getattr(args,'jijia_step_grab',False):planner+=['--step-grab']
        if getattr(args,'terrain_adapt',False):
            planner+=['--adapt-slope-deg',str(args.terrain_slope_deg),
                '--pelvis-drop-m',str(getattr(args,'terrain_pelvis_drop_m',0.))]
        if args.navigation_velocity_topic:planner+=['--navigation-velocity-topic',args.navigation_velocity_topic]
    elif jijia:
        from jijia_tracker_session import reference_command
        planner=reference_command(args,root,py,log,port=pose_port,command_port=command_port)
    bridge=[str(py),str(root/'scripts/simulation_bridge.py'),'--operator-state',str(state_path),
        '--operator-profile',str(profile),'--ros-domain-id',environment['ROS_DOMAIN_ID'],'--init-pose','default','--no-scene-zmq','--robot-pose-pub-port','0']
    if sim and hasattr(args,'terrain_slope_deg'):
        bridge+=['--terrain-slope-deg',str(args.terrain_slope_deg)]
    if sim and getattr(args,'terrain_adapt',False):
        bridge+=['--terrain-reference-adapted','--catch-up-clock','--physics-batch-steps','4']
    if stumble_enabled and not authored_hit_default:bridge+=['--hit-state',str(log/'planner/hit_state.json')]
    if supermimic:bridge+=['--supermimic-bundle',str(bundle)]
    if sim and (jijia or getattr(args,'mode18_forward_clip',None)):bridge+=['--record-motion']
    if not args.headless:bridge+=['--viewer']
    tracker_options=tracker_args(log,sim)
    if jijia:
        if sim:tracker_options=jijia_bundle.tracker_arguments(tracker_options)
        else:
            from jijia_tracker_session import tracker_arguments
            tracker_options=tracker_arguments(root,args.jijia_bundle,tracker_options)
    jijia_limit_mode=getattr(args,'jijia_target_limits','bundle')
    if jijia and jijia_limit_mode in ('off','walk06'):
        for flag in ('--max-target-dev','--max-target-dev-leg','--max-target-dev-waist',
                     '--max-target-dev-waist-pitch','--max-target-dev-arm','--max-target-dev-head'):
            if flag in tracker_options:tracker_options[tracker_options.index(flag)+1]='-1'
        if sim and jijia_limit_mode=='walk06':
            bridge+=['--jijia-06-limits',str(root/'config/jijia_06_target_limits.json'),
                     '--jijia-planner-status',str(log/'planner/planner_status.json'),
                     '--jijia-limit-blend-seconds',str(args.jijia_transition_seconds)]
        elif not sim and jijia_limit_mode=='walk06':
            from jijia_target_limits import Jijia06TargetLimits
            import numpy as np
            limit_config=json.loads((root/'config/jijia_06_target_limits.json').read_text())
            limit_spec=Jijia06TargetLimits(limit_config,np.zeros(31),args.jijia_transition_seconds)
            if not np.array_equal(limit_spec.enabled,np.r_[np.ones(12,dtype=bool),np.zeros(19,dtype=bool)]):
                raise SystemExit('SOC1 walk06 入口要求仅双腿限幅')
            tracker_options+=['--pose-leg-target-limit',str(float(limit_spec.bounds[0]))]
            tracker_binary=root/'runtime/aarch64/x2_deploy_jijia_ref'
            if not args.plan and not tracker_binary.is_file():
                raise SystemExit('缺少支持06分段腿部限幅的机甲Tracker程序')
    tracker=[str(tracker_binary or args.tracker_path),*tracker_options,
        '--operator-profile',str(profile),'--operator-state',str(state_path),
        '--soft-shutdown-trigger-sentinel',str(log/'stop.request')]
    tracker[tracker.index('--zmq-pose-port')+1]=str(pose_port)
    tracker[tracker.index('--zmq-debug-port')+1]=str(debug_port)
    # No MC service query, hold-for-MC, or external handoff on this route.
    tracker+=['--mc-mode-poll-s','0']
    if supermimic:
        tracker=[str(py),str(root/('scripts/supermimic_tracker.py' if sim else 'scripts/supermimic_hardware.py')),'--bundle',str(bundle),
            '--pose-port',str(pose_port),'--debug-port',str(debug_port),
            '--operator-profile',str(profile),'--operator-state',str(state_path),
            '--stop-sentinel',str(log/'stop.request'),
            '--provider',getattr(args,'tracker_provider',None) or ('cpu' if sim else 'cuda')]
        if getattr(args,'no_yaw_correction',False):tracker+=['--no-yaw-correction']
    own_node='sonic_operator_'+str(os.getpid())
    writer_nonce=uuid.uuid4().hex
    identity_path=log/'writer_identity.json';authorized_path=log/'writer_authorized.json'
    starting_path=log/'writer_starting.json'
    if not sim:tracker+=['--operator-node-name',own_node,
        '--writer-identity',str(identity_path),'--writer-authorized',str(authorized_path),
        '--writer-nonce',writer_nonce]
    guard=[str(py),str(root/'scripts/robot_writer_guard.py'),'--own-node',own_node,
        '--ready',str(log/'writer_guard_ready.json'),'--output',str(log/'writer_guard_result.json'),
        '--identity',str(identity_path),'--authorized',str(authorized_path),
        '--starting',str(starting_path),'--nonce',writer_nonce]
    commands=[('planner',planner)]+([('bridge',bridge)] if sim else [('guard',guard)])+[('tracker',tracker)]
    if args.plan:
        if jijia and not sim:print('Mode-jijia: two Enter confirmations; direct hardware; operator manages MC')
        for name,command in commands:print(name+': '+shlex.join(command))
        return
    if not sys.stdin.isatty() and (not sim or not args.duration):
        raise SystemExit('控制需要交互终端；无交互仿真检查使用 --headless --duration 秒数')
    if sim and not args.headless and not os.environ.get('DISPLAY'):
        raise SystemExit('请在桌面终端启动仿真，或加 --headless')
    ports=(pose_port,debug_port,command_port)
    reclaim_orphans(root, ports, prefix='sim_' if sim else 'real_', direct_hardware=not sim)
    sockets=subprocess.run(['ss','-H','-tlnp'],capture_output=True,text=True,check=True).stdout
    occupied = [line for line in sockets.splitlines() if len(fields:=line.split())>3
                and any(fields[3].endswith(':'+str(p)) for p in ports)]
    if occupied:
        raise SystemExit('控制端口仍被占用，请检查以下监听进程：\n'+'\n'.join(occupied))
    log.mkdir(parents=True)
    launch=dict(commands=commands,mode=args.mode,
        planner_provider=provider,operator_fsm=True,direct_hardware=not sim,mc_managed=False)
    if jijia and not sim:launch['activation']='two_enters'
    if supermimic:launch.update(tracker='supermimic',tracker_bundle=str(bundle))
    if jijia:launch.update(mode='mode-jijia',jijia_bundle=str(jijia_bundle.path),
        tracker_sha256=jijia_bundle.index['tracker_sha256'],jijia_join_seconds=args.jijia_transition_seconds,
        jijia_loop_join_seconds=args.jijia_loop_join_seconds,
        jijia_first_j=jijia_bundle.first_j,
        jijia_walk_profile=jijia_bundle.walk_profile,
        jijia_target_limits=getattr(args,'jijia_target_limits','bundle'),
        jijia_motion_adjustments=jijia_bundle.motion_adjustments)
    if jijia and sim:launch['jijia_step_grab']=getattr(args,'jijia_step_grab',False)
    if sim:launch.update(j_stumble=stumble_enabled,j_hit_default_profile=stealth_hit_default or authored_hit_default,
                         j_hit_profile='r1-1 full body with locomotion pause' if authored_hit_default else 'waist/elbow recoil' if stumble_enabled else 'brief retreat',
                         j_hit_strength=hit_strength if stumble_enabled and not authored_hit_default else None,
                         g1_zombie_arm_profile=zombie_arm_profile,
                         g1_zombie_backward_policy=zombie_backward_policy,
                         g1_zombie_motion_policy=zombie_motion_policy,
                         g1_zombie_backward_speed_scale=zombie_backward_speed_scale,
                         g1_zombie_backward_lean_rad=zombie_backward_lean_rad,
                         zombie_stance_drop_m=stance_drop,zombie_stance_widen_m=stance_widen,
                         zombie_torso_level=torso_level,zombie_leg_mode=leg_mode,
                         stealth_alternate_arms=getattr(args,'stealth_alternate_arms',False),
                         stealth_single_arm=getattr(args,'stealth_single_arm',None),
                         waist_pitch_deg=getattr(args,'waist_pitch_deg',None),
                         pelvis_pitch_deg=getattr(args,'pelvis_pitch_deg',None),
                         mode18_forward_clip=getattr(args,'mode18_forward_clip',None),
                         navigation_velocity_topic=getattr(args,'navigation_velocity_topic',None),
                         step_pause_seconds=getattr(args,'step_pause_seconds',0.),
                         step_walk_seconds=getattr(args,'step_walk_seconds',.24))
    if jijia:launch.update(j_hit_profile='02,loop03left -> 07,loop06 -> 07,stand',j_hit_strength=None)
    (log/'launch.json').write_text(json.dumps(launch,indent=2)+'\n')
    def audit(event, **fields):
        # Supervisor only, never the real-time Tracker loop. Logging failure
        # must not prevent a stop request or change the command path.
        try:
            with (log/'operator.jsonl').open('a', encoding='utf-8') as out:
                out.write(json.dumps(dict(time=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                    event=event, **fields),ensure_ascii=False)+'\n')
        except OSError:
            pass
    audit('session_start',mode=args.mode,simulation=sim)
    print('日志：'+str(log)+'\n'+help_text,flush=True)
    if jijia:print('Mode-jijia：使用动作包冻结的 SONIC 模型、PD和输出范围；03左右躯干前倾均减至25%，伸手肩部各下调8°。',flush=True)
    if jijia and sim and getattr(args,'jijia_step_grab',False):
        print('03左右各走完两步后停稳，播放同一段抓取；收手后继续走，后续循环不重复抓取。',flush=True)
    if authored_hit_default:
        print('J-hit：默认开启；先平滑停步，播放 R1-1 全身原动作 1.80～4.44 秒（含腿部），前后各 0.8 秒衔接；动作后按当前有效速度重新起步，X可取消。',flush=True)
    elif stumble_enabled:print(f'J-hit 强度：{hit_strength:g}；扭腰、后仰、侧倾与双肘弯曲目标幅度一起缩放；动作时长 0.78 秒。',flush=True)
    if sim and not jijia:print('Planner zombie arm profile: '+zombie_arm_profile+'; zero reference unchanged',flush=True)
    if sim and getattr(args,'mode18_forward_clip',None):
        print('Mode18 W3-3：收到前进或转向输入先原地抬手，抬好后再用 mode1 出发；行走保持抬手，正常停车播放原收手。',flush=True)
        print('前进速度和 Q/E 转向交给原生 mode1 规划器；W3-3 只覆盖腰、手臂和头部。',flush=True)
    if sim and getattr(args,'navigation_velocity_topic',None):
        print(f'仿真导航：ROS_DOMAIN_ID={environment["ROS_DOMAIN_ID"]}；{args.navigation_velocity_topic}；source=plan；新鲜导航速度优先于键盘心跳，X可停车。',flush=True)
    if sim and not jijia:print('Planner zombie backward policy: '+zombie_backward_policy,flush=True)
    if sim and not jijia:print(f'Planner zombie stance: pelvis -{stance_drop:.3f} m; feet total +{stance_widen:.3f} m',flush=True)
    if sim and not supermimic and not jijia:
        if getattr(args,'mode18_forward_clip',None):
            print('Planner lower body: native mode1; selected mode18 retains W3-3 upper animation',flush=True)
        else:print(f'Planner zombie lower body: mode{leg_mode}; selected mode24 retains zombie upper body',flush=True)
    if sim and not supermimic and not getattr(args,'mode18_forward_clip',None) and (
            (args.mode==18 and not getattr(args,'stealth_single_arm',None))
            or (args.mode==24 and leg_mode==18)):
        from sonic_stealth_stance import STEALTH_PELVIS_LIFT_M
        print(f'Planner mode18 leg posture: pelvis target +{STEALTH_PELVIS_LIFT_M*100:g} cm; less crouch through existing IK; original foot targets',flush=True)
    if sim and getattr(args,'pelvis_pitch_deg',None) is not None:
        print(f'Planner mode18 pelvis pitch: {args.pelvis_pitch_deg:g} deg relative to ground; positive forward; original foot targets through bounded IK',flush=True)
    if sim and torso_level:print('Planner zombie torso: upright and level shoulders; generated turning retained',flush=True)
    if sim and getattr(args,'stealth_alternate_arms',False):
        from sonic_stealth_arms import CYCLE_SECONDS,AMPLITUDE_SCALE,WAIST_YAW_SWING_RAD,SHOULDER_LINE_TILT_RAD,WAIST_PITCH_TARGET_RAD
        waist_pitch_deg=getattr(args,'waist_pitch_deg',None)
        if waist_pitch_deg is None:waist_pitch_deg=math.degrees(WAIST_PITCH_TARGET_RAD)
        cycle_text=('two gait steps; frozen during landed holds' if getattr(args,'step_pause_seconds',0.)
                    else f'{CYCLE_SECONDS:g} s of action time')
        print(f'Planner mode18 upper body: bent-elbow alternating front raises; lowered upper arms beside body, elbows 90 deg; native mode18 head; waist pitch request {waist_pitch_deg:g} deg relative to pelvis, clipped to effective joint limits; palms down; waist yaw +/-{math.degrees(WAIST_YAW_SWING_RAD)*AMPLITUDE_SCALE:.2f} deg; higher arm shoulder lower, shoulder line +/-{math.degrees(SHOULDER_LINE_TILT_RAD)*AMPLITUDE_SCALE:.2f} deg; cycle {cycle_text}; native mode18 stealth root/legs',flush=True)
    if sim and getattr(args,'step_pause_seconds',0.):
        from sonic_step_rhythm import StepRhythm,BRAKE_SECONDS
        rhythm=StepRhythm(args.step_walk_seconds,args.step_pause_seconds)
        print(f'步态停顿：仅左脚在前时保持 {rhythm.actual_pause_seconds:.2f} 秒；右脚在前时继续迈步。',flush=True)
        print(f'停顿后重新迈步：用 {BRAKE_SECONDS:.2f} 秒平滑恢复步速。',flush=True)
        if getattr(args,'stealth_alternate_arms',False):
            print(f'迈步时反侧配手：左脚配右手、右脚配左手，同步转体和换手；落脚停顿时保持当前上半身姿态，两步完成往返，停顿不累计动作相位；腰部俯仰请求 {waist_pitch_deg:g}°，保留关节约束和正常转向。',flush=True)
    if sim and getattr(args,'stealth_single_arm',None):
        side=args.stealth_single_arm
        print('Planner mode18 arms: hold '+side+' forward with palm down; opposite arm hangs; fixed waist yaw '+
              ('-10' if side=='left' else '+10')+' deg; native mode24 zombie root/legs',flush=True)
    if not sim:print('实机直接控制：准备和退出为阻尼状态，请保持机器人支撑。',flush=True)
    children=[];main=None;old=None;sock=None;stop_reason='normal';last_state={}
    previous_signals={}
    stop_signal = None
    def terminal_lost(signum, _):
        nonlocal stop_signal
        if stop_signal is None:
            stop_signal = signum

    def check_stop():
        if stop_signal == signal.SIGINT:
            raise KeyboardInterrupt
        if stop_signal is not None:
            raise EOFError('terminal/process termination signal '+str(stop_signal))
    shown={};partial={};failed=None
    displayed_logs=(('tracker','[operator]'),('planner','[jijia]')) if jijia else (
        (('tracker','[operator]'),('planner','[J]')) if stumble_enabled else (('tracker','[operator]'),))
    displayed_logs += (('planner', 'G1 PLANNER BACKEND:'), ('tracker', 'TRACKER BACKEND:'))
    pause_test=PlannerPauseTest(log/'planner_pause_test.json')
    brief_stop=BriefStop()
    def read_keys():
        check_stop()
        if old is None:return b''
        if not select.select([sys.stdin],[],[],0)[0]:return b''
        try:keys=os.read(sys.stdin.fileno(),256)
        except OSError as exc:
            if exc.errno in (errno.EIO,errno.EBADF):raise EOFError('terminal disconnected') from exc
            raise
        if not keys:raise EOFError('terminal EOF')
        # Stop wins over ALL Enter/movement keys in the same read.
        if any(k in keys for k in (b' ',b'\x1b',b'\x7f',b'\x08',b'\x04')):
            raise EOFError('stop key')
        return keys
    def state():
        return json.loads(state_path.read_text()) if state_path.exists() else {}
    def show():
        for name in dict(displayed_logs):
            prefixes = tuple(prefix for child, prefix in displayed_logs if child == name)
            path=log/(name+'.log')
            if not path.exists():continue
            with path.open() as f:f.seek(shown.get(name,0));new=f.read();shown[name]=f.tell()
            lines=(partial.get(name,'')+new).split('\n');partial[name]=lines.pop()
            for line in lines:
                if (line.startswith(prefixes) or (name == 'tracker' and 'TRACKER BACKEND:' in line)) and 'Type' not in line:
                    print(line,flush=True)
    try:
        for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
            previous_signals[sig]=signal.signal(sig,terminal_lost)
        if sys.stdin.isatty():
            old=termios.tcgetattr(sys.stdin);tty.setcbreak(sys.stdin)
        for name,command in commands:
            check_stop()
            if name=='tracker' and not sim:
                temporary=starting_path.with_name(starting_path.name+'.tmp')
                temporary.write_text(json.dumps(dict(nonce=writer_nonce))+'\n')
                temporary.replace(starting_path)
            with (log/(name+'.log')).open('wb') as output:
                child=subprocess.Popen(command,cwd=root,env=environment,
                    stdin=subprocess.PIPE if name=='tracker' else subprocess.DEVNULL,
                    stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
            children.append((name,child))
            if name=='tracker':main=child
            check_stop()
            if name=='planner':
                end=time.monotonic()+180
                while time.monotonic()<end:
                    read_keys() # Enter during initialization is discarded.
                    if child.poll() is not None:raise RuntimeError('Planner 初始化失败：'+str(log/'planner.log'))
                    if profile.exists() and 'READY:' in (log/'planner.log').read_text():break
                    time.sleep(.05)
                else:raise RuntimeError('Planner 初始化超时')
            if name=='guard':
                end=time.monotonic()+12
                while time.monotonic()<end:
                    read_keys()
                    if child.poll() is not None:raise RuntimeError('关节命令总线被占用或检查失败：'+str(log/'guard.log'))
                    if (log/'writer_guard_ready.json').exists():break
                    time.sleep(.05)
                else:raise RuntimeError('关节命令总线检查超时')
            if name=='tracker' and not sim:
                print('等待 DDS 发布者唯一标识核对；关节指令输出尚未启用。',flush=True)
                end=time.monotonic()+20
                while time.monotonic()<end:
                    read_keys() # Early Enter is discarded until exact GID authorization.
                    for child_name,process in children:
                        if process.poll() is not None:
                            raise RuntimeError(child_name+' 初始化失败：'+str(log/(child_name+'.log')))
                    if authorized_path.exists():
                        authorization=json.loads(authorized_path.read_text())
                        if (authorization.get('authorized') is not True or
                            authorization.get('nonce')!=writer_nonce or
                            authorization.get('pid')!=child.pid):
                            raise RuntimeError('DDS 发布者授权与当前 Tracker 不匹配')
                        print('DDS 发布者唯一标识核对通过。',flush=True)
                        break
                    time.sleep(.05)
                else:raise RuntimeError('DDS 发布者唯一标识核对超时；未启用关节输出')
        import zmq
        sock=zmq.Context.instance().socket(zmq.PUSH);sock.setsockopt(zmq.LINGER,0)
        sock.setsockopt(zmq.SNDHWM,1);sock.connect(f'tcp://127.0.0.1:{command_port}')
        values=dict(vx=0.,vy=0.,yaw_rate=0.,ttl=.6,mode=args.mode,planner_recovery_id=0,
            heading_event=0,heading_offset=0.,turn_cancel_event=0)
        began=time.monotonic();next_send=0.;next_status=began+10;recovery_shown=None
        previous_phase=None
        while True:
            check_stop()
            show();last_state=state()
            if last_state.get('fault'):raise RuntimeError(last_state['fault'])
            for name,child in children:
                if child.poll() is not None:
                    if child is main and child.returncode==0:break
                    raise RuntimeError(name+' 已退出：'+str(log/(name+'.log')))
            if main.poll() is not None:break
            now=time.monotonic()
            if args.duration and now-began>=args.duration:stop_reason='duration';break
            phase=last_state.get('phase',0)
            if phase!=previous_phase:
                audit('phase_change',previous=previous_phase,current=phase,
                    message=last_state.get('message'),prepared=last_state.get('prepared'))
                previous_phase=phase
            recovery_file=log/'planner/planner_status.json'
            try:planner_status=json.loads(recovery_file.read_text())
            except (OSError,ValueError):planner_status=dict(accepts_motion=False,state='waiting')
            recovery_id=planner_status.get('recovery_id',values['planner_recovery_id'])
            if recovery_id!=values['planner_recovery_id']:
                values=brief_stop.cancel(update_motion(values,'x'));values['planner_recovery_id']=recovery_id
                print('[planner] 自动 X：移动及转向指令已清零，控制继续。原因：'+str(planner_status.get('reason') or '未知，请检查 planner.log'),flush=True)
            recovery_state=(recovery_id,planner_status.get('accepts_motion',False))
            if recovery_state!=recovery_shown and recovery_id:
                print('[planner] '+('规划已恢复；保持站立，重新按移动键可继续。'
                      if recovery_state[1] else '正在回零/等待规划恢复，移动键暂不生效。'),flush=True)
            if recovery_state!=recovery_shown:
                audit('planner_recovery',recovery_id=recovery_id,accepts_motion=recovery_state[1],reason=planner_status.get('reason'),command=values)
            recovery_shown=recovery_state
            for key in read_keys().decode('ascii',errors='ignore').lower():
                if key in 'wasdqe123zxjkp?\r\n':
                    audit('key',key=key,phase=phase,accepts_motion=recovery_state[1],before=values)
                if key=='?':print(help_text,flush=True)
                elif key=='p':
                    if jijia:
                        print('[jijia] 本入口直接编排动作；P 规划暂停测试不启用。',flush=True)
                        continue
                    if pause_test.paused:
                        print('[test] Planner 已暂停，不延长本次测试。',flush=True)
                    elif phase!=4 or not planner_status.get('accepts_motion',False):
                        print('[test] 等待 ACTIVE 且规划正常后，再按 P 测试。',flush=True)
                    elif now-planner_status.get('time',-1)>2.:
                        print('[test] Planner 状态过期，暂停测试未执行。',flush=True)
                    else:
                        publisher=next(process for name,process in children if name=='planner')
                        try:print('[test] '+pause_test.pause(planner_status.get('worker_pid'),publisher.pid),flush=True)
                        except (OSError,ValueError) as exc:print('[test] 暂停测试未执行：'+str(exc),flush=True)
                elif key in ('\r','\n'):
                    if phase==1:main.stdin.write(b'prepare\n');main.stdin.flush()
                    elif phase==2 and last_state.get('prepared'):
                        main.stdin.write(b'go\n');main.stdin.flush()
                    else:print('等待当前准备/接管完成，再按 Enter。',flush=True)
                elif phase==4 and (planner_status.get('accepts_motion',False) or key=='x'):
                    if key in ('j','k') and not sim and not jijia:
                        print('J/K 动作试验目前仅在本地仿真开放。',flush=True)
                        continue
                    if key=='k' and brief_stop.active:
                        print('等待 J 速度恢复后，再按 K 倒放。',flush=True)
                        continue
                    if key=='j':
                        candidate=(dict(values,stumble_event=values.get('stumble_event',0)+1)
                                   if stumble_enabled or jijia else brief_stop.begin(values,now))
                    else:
                        if key in 'wasdqe123zx':values=brief_stop.cancel(values)
                        candidate=motion_update(values,key)
                    if candidate!=values:
                        values=candidate;print('command='+str(values),flush=True)
                        audit('command',key=key,command=values)
                        try:sock.send_json(values,flags=zmq.NOBLOCK)
                        except zmq.Again:pass
                elif key in 'wasdqe123zxjk':
                    print('等待规划恢复，移动按键已忽略。' if phase==4 else '尚未 ACTIVE，移动按键已忽略。',flush=True)
            resumed=brief_stop.poll(values,now,phase==4 and planner_status.get('accepts_motion',False))
            if resumed!=values:
                values=resumed;next_send=0.
                print('command='+str(values),flush=True)
                audit('command_resume',command=values)
            if phase==4 and now>=next_send:
                next_send=now+.1
                try:sock.send_json(values,flags=zmq.NOBLOCK)
                except zmq.Again:pass
            if now>=next_status:
                next_status=now+10
                audit('status',phase=phase,command=values,planner=planner_status)
                print('状态：'+last_state.get('message','等待模型和状态初始化'),flush=True)
            time.sleep(.025)
    except (KeyboardInterrupt,EOFError) as exc:
        stop_reason='Ctrl-C' if isinstance(exc,KeyboardInterrupt) else str(exc)
    except Exception as exc:
        failed=exc;stop_reason=str(exc)
    finally:
        for sig in previous_signals:signal.signal(sig,signal.SIG_IGN)
        try:
            pause_test.close()
        except OSError as exc:
            audit('cleanup_error', module='planner_pause', error=str(exc))
            failed = failed or exc
        if old is not None:
            try:termios.tcsetattr(sys.stdin,termios.TCSADRAIN,old)
            except termios.error:pass
        try:print('请求阻尼退出：'+stop_reason,flush=True)
        except OSError:pass
        if main and main.poll() is None:
            try:
                try:main.stdin.write(b'stop\n');main.stdin.flush();main.stdin.close()
                except OSError:pass
                (log/'stop.request').touch()
                main.send_signal(signal.SIGINT)
                main.wait(timeout=20)
            except (subprocess.TimeoutExpired, OSError) as exc:
                audit('cleanup_error', module='tracker', error=str(exc))
                failed = failed or exc
        if not sim and main and main.poll() is None:
            # Keep the reference and writer guard alive while the Tracker still
            # owns the motors. A timeout is not permission to cut motor output.
            print('Tracker 阻尼退出超时；保留 Planner 和 guard，请现场确认急停及控制权。未完成退出。', flush=True)
            raise RuntimeError(f'Tracker PID {main.pid} 未安全退出，日志：{log}')
        for name,child in reversed(children):
            if child.poll() is None:
                try:
                    if not stop_sim_child_group(child):
                        raise RuntimeError(f'{name} 清理超时 PID {child.pid}')
                except (OSError, RuntimeError) as exc:
                    audit('cleanup_error', module=name, error=str(exc))
                    failed = failed or exc
        if sock is not None:sock.close()
        try:show()
        except OSError:pass
        final=state()
        if supermimic and failed is None and (final.get('fault') or (main and main.returncode not in (None,0))):
            failed=RuntimeError(final.get('fault') or 'SuperMimic Tracker 退出异常：'+str(main.returncode))
        audit('session_stop',reason=stop_reason,children={name:child.returncode for name,child in children})
        (log/'session_result.json').write_text(json.dumps(dict(stop_reason=stop_reason,
            state=final,children={name:child.returncode for name,child in children}),indent=2)+'\n')
        for sig,handler in previous_signals.items():signal.signal(sig,handler)
        try:print('会话结束；日志：'+str(log),flush=True)
        except OSError:pass
    if not sim and main is not None and main.returncode not in (None,0):
        failed = failed or RuntimeError('实机 Tracker 非正常退出，请核对控制权和日志')
    if failed:raise RuntimeError('控制会话已停止：'+str(failed))
