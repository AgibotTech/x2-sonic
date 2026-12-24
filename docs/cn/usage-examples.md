# 使用示例

[English](../en/usage-examples.md)

## 目录

1. [Pico 输入与参数](#1-pico-输入与参数)
2. [键盘按键和模式](#2-键盘按键和模式)
3. [ROS Planner 示例](#3-ros-planner-示例)
4. [启动计划、独立 Planner 与闭环仿真](#4-启动计划独立-planner-与闭环仿真)

## 1. Pico 输入与参数

以下命令在操作电脑的 SONIC 根目录执行。

### 1.1 切换为无窗口仿真或查看启动计划

先按[快速开始](getting-started.md#4-pico-遥操作仿真)跑通一次桌面仿真。以下只说明与默认流程的区别。

| 选项 | 用在哪个命令 | 有什么不同 |
| --- | --- | --- |
| `--headless` | `./bin/sonic sim` | 运行仿真但不打开窗口；接收服务、Pico 发送端和退出顺序不变。 |
| `--plan` | `./bin/sonic sim` 或 `./bin/sonic pico-sim` | 只打印启动命令，不启动进程，也不代表完成运行验证。 |

1. 在操作电脑的 SONIC 根目录执行对应命令。无窗口模式用下列第一条**替换**快速开始中终端 2 的命令；只查看计划则选择后两条：

   ```bash
   ./bin/sonic sim --headless
   ./bin/sonic sim --plan
   ./bin/sonic pico-sim --plan
   ```

2. 无窗口运行时，从启动终端打印的日志目录打开 `tracker.log`，检查是否出现 `CONTROL`；发送端核对数据状态。如果只是查看计划，看到计划打印并退出即可。
3. 结束后按[快速开始的退出顺序](getting-started.md#42-启动和退出仿真)停止各终端。下次去掉 `--headless`，即可恢复桌面窗口。

### 1.2 遥操作方式

仿真和真机的 `LOCOMOTION` 都使用共享 G1 Planner，支持连续前后、侧移和转向；不提供 X/Y 前进速度档、预制步或蹲姿叠加。全身 SMPL 输入不变。真机进入控制后先松开左扳机，再重新按住使能。

程序初始处于 `OFF`（遥操作关闭）状态。`LOCOMOTION` 表示摇杆行走，`WHOLE_BODY` 表示人体全身跟踪。组合键按下后松开，等待终端显示模式变化，再进行下一步。

本文中的左扳机和右扳机指 Pico 手柄上的 trigger 按键。

| 操作 | 功能 |
| --- | --- |
| 同时按下 A+B+X+Y | 从 OFF 进入 LOCOMOTION；在活动模式中使用该组合键则回到 OFF |
| LOCOMOTION 中，按住左扳机并推动左摇杆 | 控制前后行走和左右侧移 |
| LOCOMOTION 中，按住左扳机并左右推动右摇杆 | 控制转向 |
| 松开左扳机或将摇杆归零 | 停止行走 |
| 停车后，按住右扳机并按 B | 在 LOCOMOTION 与 WHOLE_BODY 之间切换；进入全身模式时自动接入新鲜的人体姿态数据 |
| 单独长按 X 至少 0.8 秒 | 开始记录完整人体与手柄数据，开始时保持静止 |
| 单独长按 Y 至少 0.8 秒 | 结束记录并保存 NPZ（NumPy 压缩数组格式，包含完整人体与手柄数据），终端打印保存路径 |

**摇杆行走：**先进入 LOCOMOTION，再按住左扳机，缓慢推动摇杆。摇杆幅度决定目标速度，松开扳机或拨回中心即清零。

**全身跟踪：**先停车，站稳并保持自然姿态，按“右扳机+B”进入 WHOLE_BODY。身体数据有效时，终端会显示 `WHOLE-BODY ENGAGED`，随后应持续显示 `body OK`，发送频率约为 50 Hz。先做小幅手臂、腰部及膝踝动作，再逐步增加动作幅度。结束时站稳，再按“右扳机+B”返回 LOCOMOTION。

全身跟踪的动作幅度受机器人结构、关节运动范围和平衡控制影响，小步和短距离侧移的响应可能偏小。需要主动控制行走和转向时，可使用摇杆行走模式。

**数据中断后的恢复：**出现身体数据过期或冻结时，先停止动作，检查并恢复 Pico 全身追踪。若当前仍处于 WHOLE_BODY，先按“右扳机+B”退出，再重复该操作重新接入，确认终端显示 `WHOLE-BODY ENGAGED` 和 `body OK`。

> **实机安全（Pico 和键盘均适用）：** SONIC 接管时机器人可能突然动作或摔倒。接管前必须可靠吊装防坠、清空危险区域，并由专人在危险区外值守硬件急停。仅在厂商明确允许时，由受训人员在安全位置握住颈后把手辅助稳住机身。详见[实机接管安全要求](getting-started.md#5-pc2-实机部署与预检)。

紧急情况优先使用硬件急停。软件停止手势和正常退出见 [Pico 遥操作真机](getting-started.md#6-pico-遥操作真机)。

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
