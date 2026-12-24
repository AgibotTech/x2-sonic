# 架构

[English](../en/architecture.md)

## 目录

1. [Pico 与步态 Planner](#1-pico-与步态-planner)
2. [键盘、ROS 与 G1 Planner](#2-键盘ros-与-g1-planner)
3. [共用 Tracker、仿真桥和 PC2 部署](#3-共用-tracker仿真桥和-pc2-部署)

## 1. Pico 与步态 Planner

### 1.1 运行流程

全身遥操作时，Pico 通过 XRoboToolkit 发送 SMPL 人体数据，由 SONIC 45K-dual 双头 Tracker 直接跟踪。仿真和真机的摇杆模式复用键盘的 G1 Planner（`app/models/planner_sonic.onnx`）和 G1→X2 重定向，再将姿态交给 Pico Tracker。新链路尚未完成真机闭环验收。

```mermaid
flowchart TB
    Pico["Pico：身体姿态与控制器输入"] --> Receiver
    subgraph Operator["操作电脑"]
        Receiver["接收服务 / XRoboToolkit SDK"] --> Sender["Intent Sender：校准与模式"]
        Sender -->|全身遥操作| LocalSMPL["SMPL 人体数据"] --> Local["双头 Tracker：CPU 推理"]
        Sender -->|Locomotion| LocalPlanner["本地 G1 Planner + G1→X2 重定向"] -->|X2 参考动作| LocalWatchdog["本地 Pose Watchdog"] --> Local
        Local -->|ROS 2 关节命令| Sim["MuJoCo ROS Bridge：Domain 77"]
        Sim -->|ROS 2 关节状态| Local
    end
    subgraph Robot["实机"]
        Planner["PC2：G1 Planner + G1→X2 重定向"] -->|X2 参考动作| Watchdog["PC2：Pose Watchdog"]
        Watchdog -->|检查后的动作参考| Tracker["PC2：45K-dual 双头 Tracker"]
        RobotSMPL["SMPL 人体数据"] --> Tracker
        Tracker -->|跟踪命令| PC1["PC1：HAL / MC"]
        PC1 -->|实机状态| Tracker
    end
    Sender -->|实机 Locomotion| Planner
    Sender -->|实机全身遥操作| RobotSMPL
```

箭头表示数据方向。MuJoCo 的状态反馈留在操作电脑；实机的状态反馈来自 PC1。

安装后先让 Pico 连上接收服务并完成校准。确认身体数据正常后，可以选择本地仿真或实机遥操作。本地仿真由 MuJoCo 提供机器人状态，使用 CPU 推理和独立的 ROS domain 77。

### 1.2 源码入口

| 路径 | 用途 |
| --- | --- |
| app/gear_sonic/scripts/live_pico_smpl_teleop.py | 通过 XRoboToolkit SDK 读取并转换 Pico 身体姿态 |
| app/gear_sonic/scripts/pico_intent_sender.py | 模式状态机、摇杆输入、全身 intent 发布、头部和手腕映射、记录与日志 |
| app/gear_sonic/utils/teleop/vr/intent_decoder.py | Pico 控制器按键、扳机、摇杆和模式切换规则 |
| `app/gear_sonic/scripts/pico_g1_commands.py` | 把本地摇杆指令转换为 G1 速度指令，丢弃过期消息 |
| app/gear_sonic/utils/teleop/zmq/zmq_planner_sender.py | ZMQ pose 消息打包和发送辅助代码 |
| app/locomotion/scripts/g1_reference_stream.py | 共享 G1 推理、重定向和姿态发布 |
| app/gear_sonic_deploy/scripts/x2_mujoco_ros_bridge.py | 本地 MuJoCo 仿真与 ROS 2 关节状态/命令桥接 |

## 2. 键盘、ROS 与 G1 Planner

步态内部候选由键盘或 ROS 接收速度和步态输入，经 G1 Planner 推理、重定向为 X2 姿态参考。组合仿真会话通过本机 ZMQ 把参考交给 Tracker。独立 ROS Planner 由下游接收参考，自身不启动 Tracker。两条只读启动计划已通过实测，闭环仍待验收。[步态示例](usage-examples.md#4-启动计划独立-planner-与闭环仿真)

### 键盘运动控制

默认 SONIC 步态键盘控制在 ACTIVE 状态下生效，各按键含义如下：

| 按键 | 功能 | 每次按下的变化 | 速度限制 |
| --- | --- | --- | --- |
| W | 增加前进速度 | `vx +0.1 m/s` | 最大 `+1.0 m/s` |
| S | 减少前进速度 / 后退 | `vx -0.1 m/s` | 最小 `-0.3 m/s` |
| A | 增加左移速度 | `vy +0.1 m/s` | 最大 `+0.8 m/s` |
| D | 增加右移速度 | `vy -0.1 m/s` | 最小 `-0.8 m/s` |
| Q | 增加左转角速度 | `yaw_rate +0.1 rad/s` | 最大 `+0.9 rad/s` |
| E | 增加右转角速度 | `yaw_rate -0.1 rad/s` | 最小 `-0.9 rad/s` |
| X | 停车并取消转向 | 速度清零 | — |

W/S/A/D 每按一次累计调整目标速度，松开按键后仍保持运动；Q/E 每次分别将 `yaw_rate` 增加/减少 `0.1 rad/s`，限幅为 `-0.9～0.9 rad/s`，松开按键后保持；X 将速度和角速度清零并取消转向。表中数值为指令限幅，并非实机测得的速度上限。普通 SONIC 的仿真和实机共用 `app/locomotion/scripts/operator_session.py` 的按键处理，特殊模式（如 mode-jijia、SuperMimic）的既有按键约定不变。

### 运行日志

仿真与实机均在运行端本地落盘，启动时打印日志目录。`<run>` 为时间戳（Pico 路线另附微秒和 PID）。

| 启动入口 | 日志目录（相对 SONIC 根目录） | 主要内容 |
| --- | --- | --- |
| `service` | `logs/service_<run>/` | `output.log`：接收服务终端输出 |
| `pico-sim` / `pico-robot` | `logs/pico-sim_<run>/` / `logs/pico-robot_<run>/` | `output.log`：模式切换、摇杆、扳机、人体数据状态、发送频率和异常 |
| `sim` / `stack` | `logs/sim_<run>/` / `logs/<设备名称>_<run>/` | `supervisor.log`、`planner.log`、`watchdog.log`；仿真另有 `bridge.log`、`tracker.log`，实机另有 `deploy.log`、`hand_bridge.log` |
| `locomotion sim` / `locomotion real` | `app/locomotion/logs/sim_<run>/` / `app/locomotion/logs/real_<run>/` | `operator.jsonl`：UTC 时间、按键、目标速度、状态切换、恢复和退出；另有 Planner、Tracker、仿真桥或实机关节命令守卫日志及 `session_result.json` |
| `locomotion planner-ros` | `app/locomotion/logs/planner_ros_<run>/` | 独立 ROS Planner 日志 |

Pico 接收、发送和实机部署的终端输出同时落盘；原有 `logs/pico_tapes/` 录制及 Tracker 数据文件保留。摇杆诊断按至少 1 秒的间隔汇总，避免逐帧打印。PC2 日志需在 PC2 上查看，操作电脑日志在本机查看；日志文件不自动上传。

`[planner_tx]` 显示发送计数和机器人时钟反馈状态；`[pico_rx]` 区分收包、解码、应用和阻断原因。退出时 `planner/planner_timing.json` 的 `pico_input` 保存分类计数，避免仅从零速站立误判为未收到指令。新鲜度协议见[接口说明](interfaces.md#14-pico-指令新鲜度)。

## 3. 共用 Tracker、仿真桥和 PC2 部署

两条路线共用 `app/gear_sonic_deploy/` 的 C++ Tracker 和 MuJoCo 桥，步态与 Pico 的模型、配置和会话各自独立。步态设计复用 PC2 镜像与挂载。目标 PC2 运行仍待验收。[PC2 部署](getting-started.md#5-pc2-实机部署与预检)

### 3.1 Pico 的 PC2 运行流程

实机全身遥操作和 Locomotion 都由 PC2 的双头 Tracker 生成跟踪指令，再交给 PC1 的 HAL/MC。Locomotion 模式的 G1 重定向参考动作先经过 Pose Watchdog。

PC2 预检通过后，按 PC2 部署页确认 PC1 上的 HAL 和 MC 状态。运行期间，PC1 提供实机状态，PC2 根据状态和动作参考计算跟踪指令。结束后确认 MC 已接管。

### 3.2 源码入口

| 路径 | 用途 |
| --- | --- |
| app/locomotion/scripts/g1_reference_stream.py | 共享 G1 推理、重定向和姿态发布 |
| app/gear_sonic_deploy/scripts/x2_pose_watchdog.py | 检查规划参考数据新鲜度并进行超时回退 |
| `app/gear_sonic_deploy/start_x2_deploy_ritual.sh` | 实机启动环境模板和运行入口；由统一 stack 命令调用 |
| app/gear_sonic_deploy/deploy_x2.sh | 实机部署流程、gantry-aware 预检（吊装状态感知：检测到机器人被吊起时采用更保守的检查项）和 MC 交接 |
| app/gear_sonic_deploy/scripts/x2_preflight.py | 检查关节状态、IMU、MC 状态提示和命令发布冲突 |
| app/gear_sonic_deploy/src/x2/agi_x2_deploy_onnx_ref/src/ | C++ tracker/deploy 的输入、观测构造、安全检查、ONNX 推理和 AimDK I/O 源码 |

### 3.3 复用 PC2 容器

```mermaid
flowchart TB
    Run["宿主机：运行 run.sh"] --> Exists{"已有 sonic-pc2？"}
    Exists -->|否| Create["用现有本地镜像创建 sonic-pc2"]
    Exists -->|有| Match{"镜像 ID 与挂载配置匹配？"}
    Match -->|匹配| Running{"容器在运行？"}
    Running -->|是| Shell["进入容器 Bash"]
    Running -->|已停止| Start["启动原容器"] --> Shell
    Match -->|不匹配| Notice["提示切换；不自动停止旧容器"]
    Notice --> Stop["退出旧终端，确认无任务后停止旧容器"]
    Stop --> Replace["显式运行 run.sh --recreate"] --> Create
    Create --> Shell
```

平时输入 `exit` 只退出 Bash；再执行 `run.sh` 即可进入原容器。更新镜像后，重启旧容器也不会换镜像，须用 `--recreate` 替换**已停止**的容器。替换会丢弃旧容器自己的文件层，不会删除宿主机挂载的项目。`run.sh` 不构建镜像，也不运行 `build.sh`。

### 3.4 复用项目构建缓存

```mermaid
flowchart TB
    Default["build.sh：默认下载源"] --> Ready
    CN["build.sh -cn：国内镜像优先"] --> Ready
    Ready{"已有可复用的 ORT 产物？"}
    Ready -->|有| Build["构建 SONIC 与运行预检"]
    Ready -->|需要准备 ORT| Check{"已缓存所需文件？"}
    Check -->|命中| Compile["复用 .build 中间产物，继续构建 ORT"]
    Check -->|缺失或校验失败| Download["按所选来源下载，校验 SHA-256 后写入缓存"]
    Download --> Compile
    Compile --> Install["安装开发库和 wheel 到 .deps/onnxruntime"]
    Install --> Build
```

`.downloads/` 存放已校验的 ONNX Runtime 源码包、需要时下载的 cuDNN wheel，以及普通 Python 依赖的 pip 缓存。`.build/` 保存编译中间产物，`.deps/` 保存安装结果。这些目录都在宿主机的项目挂载里：退出、换容器、切换 `-cn` 都不会清空它们。构建成功后无需退出重进。
