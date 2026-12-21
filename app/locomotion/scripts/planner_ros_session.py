"""SOC1 ROS2 Planner session; no terminal input, Tracker or MC management."""
import datetime
import shlex
import signal
import subprocess
import time
from planner_ros_service import notify_systemd


def run(args,root,py,environment):
    log=root/'logs'/datetime.datetime.now().strftime('planner_ros_%Y%m%d_%H%M%S')
    planner=[str(py),str(root/'scripts/g1_reference_stream.py'),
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
        '--pose-transport','ros2','--pose-topic',args.pose_topic,
        '--pose-frame-id',args.pose_frame_id,'--command-transport','ros2',
        '--velocity-topic',args.velocity_topic,'--gait-service',args.gait_service,
        '--command-timeout',str(args.command_timeout),'--velocity-source',args.velocity_source,
        '--duration',str(args.duration)]
    if getattr(args,'keyboard_actions',False):
        planner+=['--enable-blocked-step','--replay-service',args.replay_service]
        if not getattr(args,'j_hit',False):planner+=['--enable-brief-stop','--retreat-service',args.retreat_service]
    if getattr(args,'j_hit',False):
        planner+=['--enable-hit','--hit-service',args.hit_service]
    if getattr(args,'keyboard_actions',False) or getattr(args,'j_hit',False):
        planner+=['--cancel-action-service',args.cancel_action_service]
    if getattr(args,'g1_planner_cpus',None) is not None:
        planner+=['--g1-planner-cpus',','.join(map(str,args.g1_planner_cpus))]
    if args.plan:
        print('Planner only; ROS2 velocity/pose/gait; no keyboard or ZMQ sockets')
        print(shlex.join(planner));return
    log.mkdir(parents=True)
    offset=0;tail=b'';child=None;ready_notified=False
    def show():
        nonlocal offset,tail,ready_notified
        with (log/'planner.log').open('rb') as stream:
            stream.seek(offset);chunk=stream.read();offset=stream.tell()
        lines=(tail+chunk).split(b'\n');tail=lines.pop()
        for line in lines:
            print(line.decode(errors='replace'),flush=True)
            if not ready_notified and line.startswith(b'READY:'):
                notify_systemd('READY=1\nSTATUS=Planner ROS2 interfaces ready')
                ready_notified=True
    def stop(*_):
        if child is not None and child.poll() is None:
            notify_systemd('STOPPING=1\nSTATUS=Stopping Planner')
            child.send_signal(signal.SIGTERM)
    previous=signal.signal(signal.SIGTERM,stop)
    try:
        notify_systemd('STATUS=Loading Planner model and ROS2 interfaces')
        with (log/'planner.log').open('wb') as output:
            child=subprocess.Popen(planner,cwd=root,env=environment,stdout=output,
                                   stderr=subprocess.STDOUT,start_new_session=True)
            try:
                while child.poll() is None:
                    show();time.sleep(.1)
            except KeyboardInterrupt:stop()
            finally:
                stop()
                try:child.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    import os
                    os.killpg(child.pid,signal.SIGKILL);child.wait()
        show()
        if child.returncode:raise RuntimeError('Planner exited '+str(child.returncode))
    finally:
        signal.signal(signal.SIGTERM,previous)
        print('Planner 日志：'+str(log),flush=True)
