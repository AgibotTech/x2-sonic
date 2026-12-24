# 常见问题

[English](../en/faq.md)

## 目录

1. [模型下载与校验](#1-模型下载与校验)
2. [MuJoCo 窗口与桌面仿真](#2-mujoco-窗口与桌面仿真)
3. [ROS 消息与连接](#3-ros-消息与连接)
4. [PC2 镜像与容器挂载](#4-pc2-镜像与容器挂载)

## 1. 模型下载与校验

如果 `app/models/` 缺模型或只有指针，在 SONIC 根目录运行 `git lfs pull`，再重新预检。

步态候选使用独立模型，下载地址和 SHA-256 见[步态资源锁](../../app/locomotion/resources.lock.json)。这些记录不代表已确认许可；步态候选的完整构建、闭环运行和自有代码许可仍待确认。

## 2. MuJoCo 窗口与桌面仿真

| 现象 | 处理方法 |
| --- | --- |
| Pico 仿真窗口不出现 | 在图形桌面终端执行 `./bin/sonic sim`，检查 `echo "$DISPLAY"` 和 `bridge.log` 的 OpenGL、GLFW 或模型加载错误。 |
| 窗口已打开但仿真没有响应 | 查看 `tracker.log` 是否进入 `CONTROL`，检查规划器和桥接日志，并核对 Pico 遥操作模式。 |
| Pico 仿真端口已占用 | `./bin/sonic sim` 会关闭占用仿真端口的当前用户进程。其他用户的进程由所属用户或管理员处理。 |
| 步态 `--plan` 没有打开窗口 | 两条只读入口均已实测通过，运行时仅打印启动计划并自动退出。步态闭环仿真仍待验收。见[步态示例](usage-examples.md#4-启动计划独立-planner-与闭环仿真)。 |

Pico 仿真启动终端打印 `logs/sim_<时间戳>/` 的日志路径。记录文件在 `logs/pico_tapes/records/`（手动记录）、`logs/pico_tapes/sessions/`（全身跟踪）和 `logs/pico_tapes/intent_sessions/`（姿态输入）。

## 3. ROS 消息与连接

| 现象 | 处理方法 |
| --- | --- |
| Pico 无法连接 | 核对 PC Service 地址与局域网。操作电脑运行 `ss -ltn '( sport = :63901 or sport = :60061 )'`，检查头显连接端口（`63901`）与本机 SDK 的 gRPC 端点（`60061`）是否监听。 |
| 手柄在线但出现 `body STALE` | 检查 Full body、身体追踪器、校准和 Send Data，恢复数据后重新接入全身跟踪。 |
| 按 B 无法切换模式 | 进入 LOCOMOTION 后按住右扳机并按 B，等待终端显示模式变化。 |
| 显示 LOCOMOTION 但机器人不走 | 查看 `planner.log` 的 `[pico_rx]`：`no_packets` 检查目标与 5563 通道；`waiting_robot_feedback` 检查 `x2_debug` 5557 的回传；`release_left_trigger` 表示就绪后先松开左扳机；`wall_clock_future/stale` 表示仍在用旧墙钟协议，需同步更新两端代码或校准时钟。仿真端口分别为 5663、5657。 |
| 步态 ROS 找不到话题或消息类型 | 在候选集成环境中核对 ROS 域和 SDK 环境，确保只加载一份 `aimdk_msgs`，并核对候选姿态 QoS。完整 AimDK 1.2 兼容性待验证。见[候选接口](interfaces.md#2-步态-ros-话题服务和消息)。 |

## 4. PC2 镜像与容器挂载

| 现象 | 处理方法 |
| --- | --- |
| 镜像或挂载不匹配 | 核对 `~/sonic-x2` 的项目挂载和宿主 ROS、DDS 配置，按[镜像复用流程](getting-started.md#53-pc2-宿主机复用或构建镜像)切换。 |
| `CUDA planner requested ... no CUDA EP` | 核对 [PC2 GPU 前置条件](getting-started.md#51-设备固件与镜像)、ARM64 运行库及所选后端，重新运行预检。 |
| SSH 无响应 | 确认实际连接的 PC2 IP 与 `config/robot.env` 中的 `SOC1_HOST` 一致。同步脚本固定使用 `agi` 账号，不读取 `SOC1_USER`。 |
| 等待 MC 交接或正常退出超时 | 保持 SSH 打开，按[现场验收与退出](getting-started.md#6-pico-遥操作真机)确认 PC1 地址和 MC 状态。出现交接超时则收集日志联系技术支持。 |

PC2 的 `logs/<设备名称>_<时间戳>/` 保存规划器与参考转发日志，`app/log/deploy_ritual_<时间戳>/` 保存关节控制、计时与状态记录。

联系技术支持时，从对应环境的 SONIC 根目录运行 `./bin/sonic version`、`./bin/sonic verify` 和 `ls -lt logs`。提供设备环境、故障时间、复现步骤和日志归档。操作电脑可用 `tar -czf sonic-operator-logs.tar.gz logs`。PC2 可用 `tar -czf sonic-pc2-logs.tar.gz logs app/log`，尚未生成 `app/log` 时仅打包 `logs`。
