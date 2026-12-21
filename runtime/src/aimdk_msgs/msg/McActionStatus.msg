# 定义枚举字段
int32 value

# 未知状态
int32 IDLE = 0

# 运行中
int32 RUNNING = 100

# 切换中
int32 TRANSITION = 200

# 不可切换的动作
int32 UNINTERRUPTIBLE_TRANSITION = 300
