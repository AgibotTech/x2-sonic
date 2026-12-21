# Joint count N = len(joint_pos_mj); future frame count K = len(frame_index_future).
# Future arrays are flattened row-major (frame, joint/component).
# Joint order is agreed between publisher and consumer; quaternions use xyzw.
MessageHeader header
uint32 version 5
int64 frame_index
int64[] frame_index_future
float32[] joint_pos_mj
float32[] root_quat_xyzw
float32[] joint_pos_mj_future
float32[] root_quat_xyzw_future
float32[] joint_vel_mj_future
float32 future_dt_s
float32[] root_xy_world
float32 root_z_world
bool estop
