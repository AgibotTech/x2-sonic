# 接口

[English](../en/interfaces.md)

## 目录

1. [Pico 通道和配置](#1-pico-通道和配置)
2. [步态 ROS 话题、服务和消息](#2-步态-ros-话题服务和消息)
3. [单位、坐标系、QoS、超时与控制权](#3-单位坐标系qos超时与控制权)

## 1. Pico 通道和配置

### 1.1 输入与输出

Pico 通过 XRoboToolkit 向操作电脑发送头显、手柄和身体追踪数据。TCP `63901` 用于头显/设备连接；本机 PC Service 的 gRPC 端点监听 `60061`，供 SDK 读取。仿真使用本机通信与 ROS domain `77`。

### 1.2 连接配置

| 配置项 | 填写内容 |
| --- | --- |
| `ROBOT_NAME` | 设备名称，用于标识日志，例如 `x2` |
| `SOC1_HOST` | 机器人 PC2 的局域网 IP，操作电脑须能访问该地址 |
| `SOC1_USER` | PC2 的 SSH 用户名，默认 `agi` |
| `SOC0_HOST` | AimDK 运控计算单元 PC1 的 IP，由设备网络配置确定；不同机器人地址可能不同，请在 PC2 上核对路由和 PC1 地址，不要假设固定默认值 |
| `SOC0_EM_PORT` | PC1 上 MC 的环境管理器（EM）HTTP 端口（脚本内部保留 PC1 兼容别名），默认 `50080`，以设备配置为准 |
| `ROS_DOMAIN_ID` | 与机器人 HAL、MC 一致的 ROS domain，以设备配置为准 |

### 1.3 消息版本

运行工具 1.0.2 的消息子集与 AimDK `dev-v1.2.0` 对齐，包含 21 个消息和 2 个服务。机器人 HAL 与两端运行环境须使用匹配版本。

PC2 接收操作电脑的遥操作意图，通过 ROS 2 与厂商 HAL/MC 交换状态和控制数据。`SOC1_HOST` 对应 PC2，`SOC0_HOST` 对应 PC1；`SOC0`、`SOC1` 是脚本配置前缀，不是 AimDK 的 PC 编号。

## 2. 步态 ROS 话题、服务和消息

下表描述内部候选接口。目标是 ROS 2 Humble 和完整 AimDK 1.2 SDK。字段与类型支持仍待验证。

| 接口 | 类型 | 方向与用途 |
| --- | --- | --- |
| `/sonic/cmd_vel` | `aimdk_msgs/msg/McLocomotionVelocity` | Planner 输入前向、侧向和偏航速度以及来源 |
| `/sonic/set_gait` | `aimdk_msgs/srv/SetGait` | Planner 接收步态编号，返回结果、说明和选定步态 |
| `/sonic/reference/pose` | `aimdk_msgs/msg/McSonicPoseRef` | Planner 以 50 Hz 输出当前姿态、未来参考和软件停止状态 |

组合仿真使用本机 ZMQ 传递参考，ROS 参考需要独立 Planner 和下游消费者。两种 `--plan` 只读检查均已通过。[步态示例](usage-examples.md#4-启动计划独立-planner-与闭环仿真)

## 3. 单位、坐标系、QoS、超时与控制权

- 机体前向和左向为正，线速度用 m/s，逆时针偏航为正，角速度用 rad/s。姿态按 31 关节 MuJoCo 顺序，单位 rad。参考根四元数为 XYZW，MuJoCo qpos 为 WXYZ。默认 `world` 为 Planner 局部参考坐标。
- 候选姿态话题使用 best-effort、keep-last 1、volatile。ROS 速度命令默认 0.6 s 超时回零。组合步态仿真使用本机 ROS 域 `87`，与 Pico 仿真的 `77` 隔离，独立 Planner 沿用启动环境的 ROS 域。
- 四组 HAL 关节命令话题归活动 Tracker 独占。目标设备的发布权、超时保护和控制交接仍待验收。
