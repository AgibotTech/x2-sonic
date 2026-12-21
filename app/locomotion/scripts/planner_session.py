"""SOC1-only keyboard/planner: publishes ROS2 pose, never starts a controller."""
from pathlib import Path
import datetime,json,math,os,select,shlex,signal,subprocess,sys,termios,time,tty
from operator_session import update_motion
from planner_pause_test import PlannerPauseTest

HELP='W/S 前后；A/D 侧向；Q/E 转向；1/2/3/Z 慢走/走路/跑步/僵尸；X 收步；P 暂停计算2秒；0/空格/Esc/Ctrl-C 发布软件急停并退出 Planner。'

def run(args,root,py,environment):
    log=root/'logs'/datetime.datetime.now().strftime('planner_only_%Y%m%d_%H%M%S')
    env=environment.copy();env['SONIC_REFERENCE_BIND_HOST']=args.pose_bind_host
    planner=[str(py),str(root/'scripts/g1_reference_stream.py'),
        '--port',str(args.pose_port),'--command-port',str(args.command_port),
        '--provider',args.planner_provider,'--mode',str(args.mode),
        '--planner-scheduling-probe',args.planner_scheduling_probe,
        '--g1-zombie-arm-profile',getattr(args,'g1_zombie_arm_profile','reach'),
        '--g1-zombie-backward-policy',getattr(args,'g1_zombie_backward_policy','mode24'),
        '--g1-zombie-motion-policy',getattr(args,'g1_zombie_motion_policy','legacy'),
        '--g1-zombie-backward-speed-scale',str(getattr(args,'g1_zombie_backward_speed_scale',1.)),
        '--g1-zombie-backward-lean-rad',str(getattr(args,'g1_zombie_backward_lean_rad',0.)),
        '--g1-onnx-threads',str(getattr(args,'g1_onnx_threads',4)),
        '--g1-horizon-policy',args.g1_horizon_policy,'--output',str(log/'planner'),
        '--initial-heading-rad',str(args.initial_heading_rad),'--estop-on-exit',
        '--pose-transport','ros2','--pose-topic',args.pose_topic]
    if getattr(args,'g1_planner_cpus',None) is not None:
        planner+=['--g1-planner-cpus',','.join(map(str,args.g1_planner_cpus))]
    if getattr(args,'operator_state',None) is not None:
        planner+=['--operator-state',str(args.operator_state.resolve()),'--operator-support','hardware']
    if args.plan:
        print('Planner only; ROS2 pose='+args.pose_topic+'; no Tracker/SSH/MC/HAL writer')
        print(shlex.join(planner));return
    if args.duration<=0. and not sys.stdin.isatty():raise SystemExit('键盘入口需要交互终端；无终端测试请指定 --duration')
    import zmq
    log.mkdir(parents=True);output=(log/'planner.log').open('wb')
    child=subprocess.Popen(planner,cwd=root,env=env,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
    sock=zmq.Context.instance().socket(zmq.PUSH);sock.setsockopt(zmq.LINGER,100)
    sock.setsockopt(zmq.SNDHWM,1);sock.connect(f'tcp://127.0.0.1:{args.command_port}')
    pause=PlannerPauseTest(log/'planner_pause_test.json')
    old=None;offset=0;tail=b'';failed=None;stopped=False
    previous_signals={}
    def stopping(*_):
        nonlocal stopped
        stopped=True
    values=dict(vx=0.,vy=0.,yaw_rate=0.,ttl=.6,mode=args.mode,planner_recovery_id=0,
                heading_event=0,heading_offset=0.,turn_cancel_event=0)
    def send(value):
        try:sock.send_json(value,flags=zmq.NOBLOCK)
        except zmq.Again:pass
    def show():
        nonlocal offset,tail
        with (log/'planner.log').open('rb') as f:f.seek(offset);chunk=f.read();offset=f.tell()
        lines=(tail+chunk).split(b'\n');tail=lines.pop()
        for line in lines:
            try:print(line.decode(errors='replace'),flush=True)
            except OSError:pass
    try:
        for signum in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
            previous_signals[signum]=signal.signal(signum,stopping)
        if sys.stdin.isatty():old=termios.tcgetattr(sys.stdin);tty.setcbreak(sys.stdin)
        print(HELP,flush=True);print('Tracker/MC 的进入与退出由下游控制器负责；本终端仅发送参考。',flush=True)
        if getattr(args,'operator_state',None) is not None:
            print('两次 Enter 在仲裁器终端操作；ACTIVE 前本终端的移动键不生效。',flush=True)
        began=time.monotonic();last_id=0;ready=False
        while child.poll() is None and not stopped:
            now=time.monotonic();show()
            if args.duration>0. and now-began>=args.duration:break
            try:status=json.loads((log/'planner/planner_status.json').read_text())
            except (OSError,ValueError):status={}
            recovery_id=status.get('recovery_id',last_id)
            if recovery_id!=last_id:
                values=update_motion(values,'x');last_id=recovery_id
                print('[planner] 自动 X：移动/转向已清零。',flush=True)
            values['planner_recovery_id']=recovery_id
            ready=status.get('accepts_motion',False) and now-status.get('time',-1)<2.
            keys=''
            if old is not None and select.select([sys.stdin],[],[],.05)[0]:
                try:raw=os.read(sys.stdin.fileno(),64)
                except OSError:break
                if not raw:break
                keys=raw.decode('ascii',errors='ignore').lower()
            if any(key in ('0',' ','\x1b','\x7f','\x08','\x03') for key in keys):break
            for key in keys:
                if key=='?':print(HELP,flush=True)
                elif key=='p' and ready:
                    try:print(pause.pause(status.get('worker_pid'),child.pid),flush=True)
                    except (OSError,ValueError) as exc:print(str(exc),flush=True)
                elif ready or key=='x':values=update_motion(values,key)
            send(values);time.sleep(.05)
        if child.poll() is not None and child.returncode:failed='Planner exited '+str(child.returncode)
    except KeyboardInterrupt:pass
    finally:
        exit_started=time.monotonic()
        if old is not None:
            try:
                termios.tcflow(sys.stdin,termios.TCOON)
                termios.tcsetattr(sys.stdin,termios.TCSANOW,old)
            except termios.error:pass
        pause.close();send(dict(values,estop=True,vx=0.,vy=0.,yaw_rate=0.))
        (log/'exit.json').write_text(json.dumps(dict(stage='waiting for Planner child',
            started_ros_ns=time.time_ns(),grace_s=8.,terminal_restore_attempted=old is not None))+'\n')
        if child.poll() is None:
            child.send_signal(signal.SIGTERM)
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGKILL);child.wait();failed='Planner did not stop within 8s'
        show();sock.close();output.close()
        (log/'exit.json').write_text(json.dumps(dict(stage='complete',child_returncode=child.returncode,
            elapsed_s=time.monotonic()-exit_started,terminal_restore_attempted=old is not None))+'\n')
        for signum,handler in previous_signals.items():signal.signal(signum,handler)
        try:print('Planner 日志：'+str(log),flush=True)
        except OSError:pass
    if failed:raise RuntimeError(failed)
