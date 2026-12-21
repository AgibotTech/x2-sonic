"""Fresh navigation takes priority over the simulator's keyboard heartbeat."""
import math
import threading


class NavigationAuthority:
    def __init__(self):
        self.navigation_until=-math.inf
        self.manual_stop_until=-math.inf

    def navigation(self,message,now):
        if now<self.manual_stop_until:return False
        ttl=float(message['ttl'])
        if not math.isfinite(ttl) or not 0.<ttl<=2.:
            return False
        self.navigation_until=now+ttl
        return True

    def keyboard(self,message,now,cancel_event):
        incoming=message.get('turn_cancel_event',cancel_event)
        if type(incoming) is int and incoming!=cancel_event:
            # X remains a deliberate stop even with an active navigation stream.
            self.manual_stop_until=now+.5
            self.navigation_until=-math.inf
            return True
        # Leave two reference ticks for the publisher to observe expiration;
        # a zero keyboard heartbeat must not turn a lost navigation heartbeat
        # into an authored normal stop or keep the old velocity alive.
        return now>=self.navigation_until+.04


class RosNavigationSubscriber:
    """Simulation-only velocity reader using the bridge's existing HAL messages.

    No pose-message overlay, gait RPC or hardware publisher is needed. Input
    validation and heartbeat freshness share the existing command inbox.
    """
    def __init__(self,topic,mode,timeout):
        import rclpy
        from rclpy.context import Context
        from rclpy.signals import SignalHandlerOptions
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
        from aimdk_msgs.msg import McLocomotionVelocity
        from planner_command_ros import CommandInbox
        self.inbox=CommandInbox(mode,timeout,source='plan')
        self.context=Context()
        rclpy.init(args=[],context=self.context,signal_handler_options=SignalHandlerOptions.NO)
        self.node=rclpy.create_node('sonic_sim_navigation',context=self.context,
            start_parameter_services=False,enable_rosout=False)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)
        self.subscription=self.node.create_subscription(McLocomotionVelocity,topic,self._velocity,qos)
        self.executor=SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,name='simulation_navigation',daemon=True)
        self.thread.start()

    def _velocity(self,message):
        try:self.inbox.velocity(message)
        except (ValueError,TypeError,OverflowError) as exc:
            self.node.get_logger().warning(f'Rejected simulation navigation velocity: {exc}',
                throttle_duration_sec=2.)

    def close(self):
        self.executor.shutdown();self.thread.join()
        self.node.destroy_node();self.context.try_shutdown()
