"""Native ROS2 pose publisher; no Tracker, MC client or HAL command writers."""
import os

def pose_message(fields,stamp=None,sequence=0,frame_id="world"):
    from aimdk_msgs.msg import McSonicPoseRef
    message=McSonicPoseRef()
    if stamp is not None:message.header.stamp=stamp
    message.header.frame_id=frame_id
    message.header.sequence=sequence % (2**32)
    message.version=5
    message.frame_index=int(fields['frame_index'][0])
    message.frame_index_future=fields['frame_index_future'].reshape(-1).tolist()
    for name in ('joint_pos_mj','root_quat_xyzw','joint_pos_mj_future',
                 'root_quat_xyzw_future','joint_vel_mj_future','root_xy_world'):
        setattr(message,name,fields[name].reshape(-1).tolist())
    message.future_dt_s=float(fields['future_dt_s'][0])
    message.root_z_world=float(fields['root_z_world'][0])
    message.estop=bool(fields['estop'][0]>=.5)
    return message

class RosPosePublisher:
    def __init__(self,topic,frame_id="world"):
        self.sequence=0
        self.frame_id=frame_id
        import rclpy
        from rclpy.context import Context
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,HistoryPolicy
        from aimdk_msgs.msg import McSonicPoseRef
        if not hasattr(McSonicPoseRef(), 'header'):
            raise RuntimeError('Rebuild aimdk_msgs Planner messages (McSonicPoseRef / SetGait): McSonicPoseRef requires MessageHeader')
        self.context=Context()
        rclpy.init(args=[],context=self.context,signal_handler_options=SignalHandlerOptions.NO)
        self.node=rclpy.create_node('sonic_planner_pose',context=self.context,
            start_parameter_services=False,enable_rosout=False)
        qos=QoSProfile(depth=1,history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        self.publisher=self.node.create_publisher(McSonicPoseRef,topic,qos)
        print(f'ROS2 pose: {topic}; type=aimdk_msgs/msg/McSonicPoseRef; '
              f'ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID","0")}; QoS=best_effort/depth1/volatile',flush=True)

    def send(self,fields,flags=0):
        self.publisher.publish(pose_message(fields,self.node.get_clock().now().to_msg(),self.sequence,self.frame_id))
        self.sequence+=1

    def close(self):
        self.node.destroy_node()
        self.context.try_shutdown()
