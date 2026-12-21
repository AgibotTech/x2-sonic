"""Bounded ROS2 command inbox; callbacks never run on the reference publisher."""
import math
import threading
import time
from g1_modes import parse_mode, decode_command
from sonic_x2_planner import Command


class CommandInbox:
    pulse_seconds=.2
    pulse_wait_seconds=3.
    # Compare with the request snapshot, so small stick noise cannot accumulate.
    pulse_input_tolerance=.03
    pulse_stop_threshold=.02

    def __init__(self, mode, timeout, source='', actions=False, hit_enabled=False,
                 fixed_zombie_velocity=False):
        self.lock=threading.Lock()
        self.mode=mode
        self.timeout=timeout
        self.source=source
        self.plan_until=0.
        self.fixed_zombie_velocity=fixed_zombie_velocity
        self.ready=False
        self.recovery_id=0
        self.pending=None
        self.actions=actions or hit_enabled;self.latest_velocity=None;self.pulse=None
        self.pulse_event=0;self.cancel_event=0;self.replay_event=0;self.replay_pending=None;self.cancel_until=0.
        self.pulse_end_reason=''
        self.hit_enabled=hit_enabled;self.hit_available=False;self.hit_busy=False
        self.hit_event=0;self.hit_pending=None

    def set_ready(self, ready, recovery_id):
        with self.lock:
            if not ready or recovery_id != self.recovery_id:
                self.pending=None;self.latest_velocity=None;self.pulse=None;self.replay_pending=None
                self.hit_pending=None;self.hit_available=False;self.hit_busy=False
                self.plan_until=0.
            self.ready=ready
            self.recovery_id=recovery_id

    def set_hit_state(self, walking, busy):
        """Publisher lifecycle feedback; a queued request reserves the action."""
        with self.lock:
            self.hit_available=self.ready and walking
            self.hit_busy=busy or self.hit_pending is not None

    def _hit_motion_allowed(self, values):
        return (self.mode==24 and values['vx']>.05
                and values['vy']==0.)

    def _planner_velocity(self, values):
        """Mode24 uses fixed speeds for each nonzero input direction."""
        if not self.fixed_zombie_velocity or self.mode!=24:return values
        if not all(math.isfinite(value) for value in values.values()):
            raise ValueError('invalid/non-finite command')
        return dict(vx=.4 if values['vx']>0. else values['vx'],
                    vy=math.copysign(.4,values['vy']) if values['vy'] else 0.,
                    yaw_rate=math.copysign(.1,values['yaw_rate']) if values['yaw_rate'] else 0.)

    def _validate_velocity(self, values):
        decode_command(dict(values,ttl=self.timeout),Command())

    def velocity(self, message, now=None):
        now=time.monotonic() if now is None else now
        values=dict(vx=float(message.forward_velocity),vy=float(message.lateral_velocity),
                    yaw_rate=float(message.angular_velocity))
        with self.lock:
            # Convert mode24 intent before bounds validation, under the gait lock.
            values=self._planner_velocity(values)
            self._validate_velocity(values)
            if self.source and message.source != self.source:return False
            if not self.ready:return False
            # Only an accepted plan heartbeat renews its exclusive velocity window.
            # Drop other sources without caching them or changing pending actions.
            if message.source!='plan' and now<self.plan_until:return False
            if self.pulse:
                saved=self.pulse['saved']
                stopped=max(abs(v) for v in values.values())<=self.pulse_stop_threshold
                was_moving=max(abs(v) for v in saved.values())>self.pulse_stop_threshold
                changed=any(abs(values[k]-saved[k])>self.pulse_input_tolerance+1e-9 for k in values)
                if changed or (stopped and was_moving):
                    self.pulse=None;self.pulse_end_reason='new_velocity'
            self.pending=(values,now,self.recovery_id)
            self.latest_velocity=self.pending
            if message.source=='plan':self.plan_until=now+self.timeout
            return True

    def gait(self, value):
        mode=parse_mode(value)
        with self.lock:
            changed=mode!=self.mode
            if changed:
                self.pulse=None;self.replay_pending=None;self.pulse_end_reason='gait_change'
                self.hit_pending=None;self.hit_available=False
            self.mode=mode
            if changed and self.fixed_zombie_velocity and mode==24 and self.latest_velocity is not None:
                values,received,recovery_id=self.latest_velocity
                self.latest_velocity=(self._planner_velocity(values),received,recovery_id)
                self.pending=self.latest_velocity
        return mode

    def action(self, kind, now=None):
        """Request an action without creating or refreshing velocity authority."""
        now=time.monotonic() if now is None else now
        with self.lock:
            latest=self.latest_velocity
            if kind=='cancel' and self.actions:
                self.pulse=None;self.replay_pending=None;self.cancel_event+=1;self.cancel_until=now+.5
                self.hit_pending=None;self.hit_busy=False
                self.pulse_end_reason='cancel'
                if latest is not None:
                    self.latest_velocity=(dict(vx=0.,vy=0.,yaw_rate=0.),latest[1],latest[2])
                    self.pending=self.latest_velocity
                return True,'Actions cancelled; velocity zeroed without refreshing heartbeat'
            if now<self.cancel_until:return False,'Recent stop takes priority'
            if not self.actions or not self.ready or latest is None:
                return False,'Planner not ready or no fresh velocity heartbeat'
            if latest[2]!=self.recovery_id or not 0<=now-latest[1]<self.timeout:
                return False,'Velocity heartbeat expired'
            if self.pulse is not None or self.replay_pending is not None or self.hit_busy:
                return False,'Action request already pending'
            if kind=='hit':
                if not self.hit_enabled:return False,'Hit action is not enabled'
                if not self.hit_available or not self._hit_motion_allowed(latest[0]):
                    return False,'Hit requires mode24 forward walking without lateral velocity; turning is allowed'
                self.hit_event+=1;self.hit_busy=True
                self.hit_pending=(self.hit_event,now,self.recovery_id)
            elif kind=='retreat':
                self.pulse_event+=1;self.cancel_event+=1
                self.pulse=dict(requested_at=now,deadline=None,saved=latest[0].copy())
                self.pulse_end_reason=''
            elif kind=='replay':
                if self.mode!=24:return False,'Leg replay requires mode24'
                self.replay_event+=1
                self.replay_pending=(self.replay_event,now,self.recovery_id)
            else:return False,'Unknown action'
            self.pending=latest
            return True,(f'Hit {self.hit_event} queued; velocity unchanged' if kind=='hit' else
                         'Retreat queued; 0.2s starts when its reference is published' if kind=='retreat' else
                         'Request queued; Planner checks current phase/history before execution')

    def retreat_reference_started(self, event, now=None):
        """Acknowledge a published packet for this request, never merely a command."""
        now=time.monotonic() if now is None else now
        with self.lock:
            latest=self.latest_velocity
            if (self.pulse is None or event!=self.pulse_event or self.pulse['deadline'] is not None
                    or not self.ready or latest is None or latest[2]!=self.recovery_id
                    or not 0<=now-latest[1]<self.timeout
                    or not 0<=now-self.pulse['requested_at']<self.pulse_wait_seconds):
                return False
            self.pulse['deadline']=now+self.pulse_seconds
            return True

    def take(self, now=None):
        now=time.monotonic() if now is None else now
        with self.lock:
            mode=self.mode
            if self.pulse is not None:
                deadline=self.pulse['deadline']
                if deadline is not None and now+1e-9>=deadline:
                    self.pulse=None;self.pulse_end_reason='elapsed'
                elif deadline is None and now-self.pulse['requested_at']>=self.pulse_wait_seconds:
                    self.pulse=None;self.pulse_end_reason='reference_wait_timeout'
                if self.latest_velocity is not None:self.pending=self.latest_velocity
            pending=self.pending;self.pending=None
            if pending is None:return None,mode
            values,received,recovery_id=pending
            remaining=self.timeout-(now-received)
            if remaining<=0 or recovery_id!=self.recovery_id or not self.ready:
                self.pulse=None;self.replay_pending=None
                self.hit_pending=None
                return None,mode
            command=dict(values,ttl=remaining,planner_recovery_id=recovery_id)
            if self.actions:
                command.update(brief_stop_event=self.pulse_event,brief_stop_active=self.pulse is not None,
                               brief_stop_end_reason=self.pulse_end_reason,turn_cancel_event=self.cancel_event)
                if self.pulse is not None:command.update(vx=-.3,vy=0.,yaw_rate=0.)
                if self.replay_pending is not None:
                    event,stamp,request_id=self.replay_pending;self.replay_pending=None
                    if now-stamp<.5 and request_id==self.recovery_id:command['blocked_step_event']=event
                if self.hit_pending is not None:
                    event,stamp,request_id=self.hit_pending;self.hit_pending=None
                    if (0<=now-stamp<.5 and request_id==self.recovery_id
                            and self.hit_available and self._hit_motion_allowed(values)):
                        command['stumble_event']=event
            return command,mode


class RosCommandSubscriber:
    def __init__(self, topic, gait_service, mode, timeout, source='', retreat_service=None, replay_service=None, cancel_service=None,
                 hit_service=None, fixed_zombie_velocity=True):
        import rclpy
        from rclpy.context import Context
        from rclpy.signals import SignalHandlerOptions
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from aimdk_msgs.msg import McLocomotionVelocity
        from aimdk_msgs.srv import SetGait
        self.inbox=CommandInbox(mode,timeout,source,actions=bool(retreat_service or replay_service),
                                hit_enabled=bool(hit_service),fixed_zombie_velocity=fixed_zombie_velocity)
        self.context=Context()
        rclpy.init(args=[],context=self.context,signal_handler_options=SignalHandlerOptions.NO)
        self.node=rclpy.create_node('sonic_planner_commands',context=self.context,
            start_parameter_services=False,enable_rosout=False)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE)
        self.subscription=self.node.create_subscription(McLocomotionVelocity,topic,self.on_velocity,qos)
        self.service=self.node.create_service(SetGait,gait_service,self.on_gait)
        self.action_services=[]
        if retreat_service or replay_service or hit_service:
            from std_srvs.srv import Trigger
            for name,kind in ((retreat_service,'retreat'),(replay_service,'replay'),(cancel_service,'cancel'),(hit_service,'hit')):
                if name:
                    def callback(request,response,kind=kind):
                        response.success,response.message=self.inbox.action(kind)
                        return response
                    self.action_services.append(self.node.create_service(Trigger,name,callback))
        self.executor=SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,name='planner_ros_commands',daemon=True)
        self.thread.start()
        print(f'ROS2 velocity: {topic}; gait service: {gait_service}; timeout={timeout}s; source={source or "plan priority (other sources after plan timeout)"}',flush=True)
        if fixed_zombie_velocity:
            print('ROS2 mode24 velocity: forward=0.4 m/s; lateral=+/-0.4 m/s; yaw=+/-0.1 rad/s; zero stops',flush=True)

    def on_velocity(self, message):
        try:self.inbox.velocity(message)
        except (ValueError,TypeError,OverflowError) as exc:
            self.node.get_logger().warning(
                f'Rejected velocity: {exc}; source={message.source}; '
                f'vx={message.forward_velocity} vy={message.lateral_velocity} yaw={message.angular_velocity}',
                throttle_duration_sec=2.)

    def on_gait(self, request, response):
        try:
            response.selected_gait=self.inbox.gait(request.gait)
            response.success=True
            response.message='Accepted; applies to subsequent planning, without refreshing velocity timeout.'
        except (ValueError,TypeError,OverflowError) as exc:
            response.success=False;response.message=str(exc)
            with self.inbox.lock:response.selected_gait=self.inbox.mode
        return response

    def close(self):
        self.executor.shutdown()
        self.thread.join()
        self.node.destroy_node()
        self.context.try_shutdown()
