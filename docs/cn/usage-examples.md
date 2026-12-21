# 使用示例

[English](../en/usage-examples.md)

## 目录

1. [Pico 输入与参数](#1-pico-输入与参数)
2. [键盘按键和模式](#2-键盘按键和模式)
3. [ROS Planner 示例](#3-ros-planner-示例)
4. [启动计划、独立 Planner 与闭环仿真](#4-启动计划独立-planner-与闭环仿真)

## 1. Pico 输入与参数

以下命令在操作电脑的 SONIC 根目录执行。

### 1.1 本地仿真

本地仿真在操作电脑运行，可通过 Pico 体验摇杆行走和全身跟踪。需要三个终端：`service` 终端保持[Pico 入门](getting-started.md#41-连接和校准-pico)的接收服务运行，`sim` 终端启动仿真，`pico-sim` 终端发送 Pico 数据。

**`sim` 终端：启动仿真窗口。**在操作电脑图形桌面的终端执行：

```bash
./bin/sonic sim
```

启动时会自动结束本包上一次遗留的仿真进程，并关闭当前用户占用仿真专用端口的进程；确认端口释放后再启动新会话。若端口由其他用户占用，当前用户无法结束该进程，需由该用户或管理员处理。

首次模型加载可能需要几十秒。启动后应出现 MuJoCo 窗口，并在 `tracker.log` 中进入 `CONTROL`。日志路径由启动终端打印，目录格式为 `logs/sim_<时间戳>/`。虚拟吊带在收到控制指令后自动释放。

**`pico-sim` 终端：发送 Pico 数据到仿真。**完成[Pico 入门](getting-started.md#41-连接和校准-pico)的连接和校准后执行：

```bash
./bin/sonic pico-sim
```

按照本文操作说明操作。`pico-sim` 的目标固定为操作电脑本机；仿真使用本机通信和 ROS domain 77，可在未连接机器人的情况下运行。

没有图形桌面时，可运行无窗口仿真：

```bash
./bin/sonic sim --headless
```

需要查看启动参数时，使用以下命令；`--plan` 只打印命令，不启动进程：

```bash
./bin/sonic sim --plan
./bin/sonic pico-sim --plan
```

结束仿真时，先停止动作并退出全身跟踪，再在 `pico-sim` 终端按 Ctrl-C，随后在 `sim` 终端按 Ctrl-C，等待程序退出。

本地仿真使用 CPU 推理，速度取决于操作电脑性能。实机后端配置和延迟验证见 [PC2 部署](getting-started.md#54-容器内准备模型编译与预检)。

### 1.2 遥操作方式

程序初始处于 `OFF`（遥操作关闭）状态。`LOCOMOTION` 表示摇杆行走，`WHOLE_BODY` 表示人体全身跟踪。组合键按下后松开，等待终端显示模式变化，再进行下一步。

本文中的左扳机和右扳机指 Pico 手柄上的 trigger 按键。

| 操作 | 功能 |
| --- | --- |
| 同时按下 A+B+X+Y | 从 OFF 进入 LOCOMOTION；在活动模式中使用该组合键则回到 OFF |
| LOCOMOTION 中，按住左扳机并推动左摇杆 | 控制前后行走和左右侧移 |
| LOCOMOTION 中，按住左扳机并左右推动右摇杆 | 控制转向 |
| 松开左扳机或将摇杆归零 | 停止行走，前进速度设置恢复为 0.35 m/s |
| LOCOMOTION 中短按 X / Y | 分别降低 / 提高前进速度设置，每次 0.1 m/s，设置范围 0.3～0.5 m/s |
| 停车后，按住右扳机并按 B | 在 LOCOMOTION 与 WHOLE_BODY 之间切换；进入全身模式时自动接入新鲜的人体姿态数据 |
| 单独长按 X 至少 0.8 秒 | 开始记录完整人体与手柄数据，开始时保持静止 |
| 单独长按 Y 至少 0.8 秒 | 结束记录并保存 NPZ（NumPy 压缩数组格式，包含完整人体与手柄数据），终端打印保存路径 |

**摇杆行走：**先进入 LOCOMOTION，再按住左扳机，缓慢推动摇杆。默认前进速度设置为 0.35 m/s，后退为 0.30 m/s；摇杆幅度控制运动强度。每次停止后，前进速度设置自动复位。

**全身跟踪：**先停车，站稳并保持自然姿态，按“右扳机+B”进入 WHOLE_BODY。身体数据有效时，终端会显示 `WHOLE-BODY ENGAGED`，随后应持续显示 `body OK`，发送频率约为 50 Hz。先做小幅手臂、腰部及膝踝动作，再逐步增加动作幅度。结束时站稳，再按“右扳机+B”返回 LOCOMOTION。

全身跟踪的动作幅度受机器人结构、关节运动范围和平衡控制影响，小步和短距离侧移的响应可能偏小。需要主动控制行走和转向时，可使用摇杆行走模式。

**数据中断后的恢复：**出现身体数据过期或冻结时，先停止动作，检查并恢复 Pico 全身追踪。若当前仍处于 WHOLE_BODY，先按“右扳机+B”退出，再重复该操作重新接入，确认终端显示 `WHOLE-BODY ENGAGED` 和 `body OK`。

紧急情况优先使用硬件急停。实机连接、软件停止手势和正常退出已集中到 [PC2 部署](getting-started.md#6-pico-遥操作真机)。

## 2. 键盘按键和模式

以下是普通 SONIC 步态仿真与实机共用的按键约定，闭环行为仍待验收。特殊模式（如 mode-jijia、SuperMimic）仍使用各自的按键约定。

| 按键 | 行为 |
| --- | --- |
| W/S、A/D | 前后或侧向速度每次调整 0.1 m/s |
| Q/E | 每次将转向角速度增加/减少 0.1 rad/s，范围 -0.9～0.9 rad/s，松键保持 |
| 1/2/3/Z | 慢走、走路、跑步或僵尸步态 |
| X | 清零移动和转向角速度，继续会话 |
| 空格、Esc、Backspace、Ctrl+C | 请求阻尼并退出组合仿真 |

`--mode 1` 选用慢走。组合仿真设计为依次等待 `DAMPING`、`JOINT_DEFAULT` 和 `ACTIVE at zero speed`，进入 ACTIVE 后才接受移动键。

## 3. ROS Planner 示例

`./bin/sonic locomotion planner-ros --plan --mode 1` 已实测通过，可在操作电脑查看独立 ROS Planner 的启动计划。候选接入示例是以 `gait: 1` 调用 `/sonic/set_gait`，经 `/sonic/cmd_vel` 输入速度，并由下游接收 `/sonic/reference/pose`。消息兼容性和运行流程仍待验收。[候选 ROS 接口](interfaces.md#2-步态-ros-话题服务和消息)

## 4. 启动计划、独立 Planner 与闭环仿真

在操作电脑的 SONIC 根目录执行两条已实测通过的只读检查。

```bash
./bin/sonic locomotion sim --plan --mode 1
./bin/sonic locomotion planner-ros --plan --mode 1
```

两条命令打印子进程启动计划后自动退出。组合仿真计划包含 Planner、Tracker 和 MuJoCo 桥。独立 Planner 计划面向 ROS 参考发布，下游消费者需单独集成。SONIC 中的完整构建、闭环仿真和实机仍待验收。
