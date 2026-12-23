# SONIC 运动控制 · 灵犀 X2 T2D5

[English](README.md)

## 目录

1. [项目简介](#1-项目简介)
2. [功能说明](#2-功能说明)
3. [运行平台](#3-运行平台)
4. [文档](#4-文档)
5. [许可证](#5-许可证)
6. [上游依赖与随包资产](#6-上游依赖与随包资产)

## 1. 项目简介

这个项目用 Pico 头显和手柄控制灵犀 X2 T2D5：可以用摇杆让机器人移动，也可以让它跟随操作者的全身动作。第一次使用，建议从 [Pico 桌面仿真](docs/cn/getting-started.md) 开始：在操作电脑上用 MuJoCo（物理仿真软件）观察虚拟 X2 的动作，不用连接机器人。键盘和 ROS 步态仍是候选功能，不作为已验收的入门路线。

项目基于 [NVIDIA SONIC](https://github.com/NVlabs/GR00T-WholeBodyControl) 的部署代码，复用社区项目 [SONIC X2](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2) 为 X2 训练的模型，并加入 X2 实机部署、关节控制调优和桌面仿真。下文的 Planner 指生成参考动作的模块，Tracker 指根据参考动作计算关节目标的模块。

- **Locomotion（移动）** 支持 Pico 摇杆和键盘控制。Pico 摇杆路线使用 SONIC X2 项目的 KPlanner 生成 X2 参考动作，由同项目的 SONIC 45K-dual Tracker 跟踪。键盘路线将 NVIDIA GEAR-SONIC 原生 G1 Planner 的输出重定向为符合 X2 机器人模型和 31 个策略关节顺序的参考姿态，再交给同一个 X2 Tracker。项目已有实机演示；本仓库的键盘发布候选仍待完成闭环验收。
- **全身遥操作** 沿用 GR00T-X2 的遥操作部署链路，通过 XRoboToolkit 接收 Pico 发送的 SMPL 人体数据，由移动任务共用的 SONIC 45K-dual Tracker 直接跟踪，实现稳定、响应及时的实机全身动作跟随。

### 项目核心贡献

1. **G1 Planner 动作重定向与零样本风格迁移** 将 SONIC 官方项目 NVIDIA GEAR-SONIC 的原生 G1 Planner 输出实时重定向为符合 X2 机器人模型与 31 自由度关节顺序的参考姿态，由 X2 Tracker 跟踪。通过优化重定向链路的运行架构与调度，降低从 Planner 输出到 Tracker 接收 X2 参考姿态的延迟，实现多种 G1 动作风格在 X2 上的零样本迁移。这条链路可作为后续开放更多动作风格接口的基础。
2. **移动和遥操任务实机稳定复现** 将社区项目 `meetsitaram/sonic-x2` 针对 X2 训练的 SONIC 45K-dual Tracker 移植到本项目的实机部署栈，并在实机上稳定复现了 `sonic-x2` 的 Locomotion 任务和 `GR00T-x2` 的全身遥操作任务。在实机部署中使用 GPU 执行 Planner 推理，并将关键任务分配到不同 CPU 核，减少对计算资源的争用。Planner 和 Tracker 的推理耗时都能稳定低于各自的控制周期预算，为状态接收、参考传递和关节指令下发留出时间余量。实机通过 AimDK 接入状态反馈与关节指令，并提供 MuJoCo 仿真验证路径。
3. **实机关节增益调优** 以 `meetsitaram/sonic-x2` 项目的原始 Kp/Kd 增益为基线，针对本项目的 X2 实机微调关节控制增益，改善实机动作跟踪的稳定性与跟随表现。

## 2. 功能说明

- **Pico 遥操作**：通过 XRoboToolkit 接收 Pico 身体姿态和手柄输入，可在全身动作跟随与摇杆移动之间切换。
- **键盘步态控制**：无需 VR 设备，可用键盘控制前进、后退、横移和转向。
- **本地 MuJoCo 仿真**：Pico 和键盘均可在操作电脑上使用。Tracker 通过 ROS 2 向 MuJoCo 发送关节命令，并接收仿真状态反馈，无需连接实机。
- **实机部署**：Tracker 运行在 PC2，通过 AimDK 获取实机状态并发送关节命令；AimDK 所称的 PC1 是运行厂商运动控制器和硬件接口（MC/HAL）的运控计算单元，脚本以 `SOC0_HOST` 配置其地址。

[![SONIC 灵犀 X2 遥操作演示](docs/assets/demo-cover.png)](docs/assets/demo.mp4)

点击封面播放演示视频。

### VR 设备与软件

- **设备：** 推荐 Pico 4，也支持 Pico 4 Ultra。准备配套手柄和 PICO Motion Tracker 身体追踪器；只有头显和手柄无法使用 **Full body** 全身追踪。
- **头显软件：** 从 [XRoboToolkit Unity Client v1.1.1 发布页](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1) 下载并安装 `XRoboToolkit-PICO-1.1.1.apk`。普通包不兼容时改用 `XRoboToolkit-PICO-1.1.1-SDK29.apk`，无需下载 `.unitypackage`。
- **操作电脑软件：** 运行 `./app/gear_sonic/install.sh` 时会安装 XRoboToolkit PC Service，无需单独安装。将头显和操作电脑接入同一局域网，并在头显的 **PC Service** 中填写操作电脑 IP（不是机器人 PC2 的 IP）。

安装、连接和全身标定步骤见 [Pico 连接和校准](docs/cn/getting-started.md#41-连接和校准-pico)。

## 3. 运行平台

| 环境 | 要求 |
| --- | --- |
| 操作电脑 | Ubuntu 22.04 x86_64、Python 3.10、ROS 2 Humble。仿真窗口需要图形桌面。 |
| 机器人 PC2 | ARM64 Jetson、JetPack 6.2 / L4T R36.4.3。在 Podman 容器内编译，复用设备的 ROS 2 Humble。 |

已有实机演示不等于已按当前公开步骤重新验收。操作电脑和 PC2 的源码构建及端到端运行仍待验收；键盘和 ROS 步态不是已验收路线。

## 4. 文档

- 先完成桌面仿真。[快速开始](docs/cn/getting-started.md)
- 仿真通过后，按需查看 Pico 和键盘步态的实机部署流程。[PC2 部署](docs/cn/getting-started.md#5-pc2-实机部署与预检)
- 查看 Pico 遥操作方式和启动参数。[使用示例](docs/cn/usage-examples.md)
- [接口参考](docs/cn/interfaces.md) — 配置、通信和消息接口
- [架构说明](docs/cn/architecture.md) — 模块分工与数据流
- [常见问题](docs/cn/faq.md) — Pico、仿真和实机排查

## 5. 许可证

现有 Pico 路线的代码和文档采用[木兰宽松许可证第 2 版](LICENSE)。步态候选的自有贡献许可尚待权利方确认；Pico 模型权重的适用许可也尚未确认。公开下载不代表获准使用或再分发，详见[第三方声明](THIRD_PARTY_NOTICES-cn.md)。

## 6. 上游依赖与随包资产

### 上游项目与依赖

各组件的许可原文与逐项说明见[第三方声明](THIRD_PARTY_NOTICES-cn.md)。

| 上游项目 | 许可 | 在本模块中的位置 | 本项目怎么用 |
| --- | --- | --- | --- |
| [SONIC X2](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/tree/29066c7ca41126ad5299f0515fbb01d9f982bb65) | 此权重的适用许可待确认 | SONIC 45K-dual Tracker | 复用上游为 X2 训练的 45K-dual Tracker，跟踪移动任务的 X2 参考动作或全身遥操作的 Pico SMPL 人体数据。以上游 Kp/Kd 为基线进行实机调优。 |
| [GEAR-SONIC / GR00T-WholeBodyControl](https://github.com/NVlabs/GR00T-WholeBodyControl) | Apache-2.0 | `app/gear_sonic/`（遥操与移动任务架构参考栈）、`app/gear_sonic_deploy/`（C++ 部署栈） | 复用官方部署代码与原生 G1 Planner。键盘移动将 G1 输出重定向为符合 X2 模型及 31 个策略关节顺序的参考姿态，由共用的 X2 Tracker 跟踪，实现多种 G1 动作风格的零样本迁移。 |
| [SONIC 论文与项目页](https://nvlabs.github.io/GEAR-SONIC/) | — | 方法说明 | 策略结构与观测维度依据该方法，本仓库不复现训练流程 |
| [IsaacLab](https://github.com/isaac-sim/IsaacLab) | BSD-3-Clause | `app/gear_sonic/isaac_utils/`、观测布局 | 沿用其 `CircularBuffer` 时序语义、rotation 工具与「temporal-axis reshape」观测布局 |
| [TinkerBuggy 模型页](https://huggingface.co/tinkerbuggy/sonic-x2) | 此权重的适用许可待确认 | KPlanner ONNX 权重（`ASSETS.lock.json` 固定修订） | 提供 Pico 摇杆移动所用 KPlanner 的 ONNX 权重。KPlanner 生成 X2 参考动作，交给 45K-dual Tracker。按锁文件下载并校验后原样使用。 |
| [XRoboToolkit SDK](https://github.com/XR-Robotics/XRoboToolkit-PC-Service) | MIT | `app/gear_sonic/scripts/live_pico_smpl_teleop.py`、`xrobotoolkit-sdk` | 接收 Pico 的 SMPL 人体数据和手柄输入，分别用于全身遥操作和摇杆移动。头显端使用 [XRoboToolkit Unity Client](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client)。 |
| [cnpy](https://github.com/rogersce/cnpy) | MIT | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/cnpy.h` | 原样引入，读取 `.npy`/`.npz` 观测数据 |
| [xml.h](https://github.com/mrvladus/xml.h) | MIT | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/xml.h` | 原样引入的 header-only XML 解析 |
| [Kornia](https://github.com/kornia/kornia) | Apache-2.0 | `app/gear_sonic/trl/utils/kornia_transform.py` | 派生旋转与四元数转换函数，源码中标注来源；上游版本与版权声明仍在核对 |
| [ONNX Runtime](https://github.com/microsoft/onnxruntime) | MIT | `app/gear_sonic/install.sh`、`tools/install-python.sh`、`assets/pc2/onnxruntime-cpu/` | 用于 Planner 和 Tracker 的 ONNX 推理，在实机上为 Planner 提供 GPU 推理支持。 操作端 x86_64 的 C++ 1.23.2 在安装时下载；PC2 使用随包的 aarch64 C++ 1.16.3 与 Python 3.10 wheel 1.23.2。 |
| [MuJoCo](https://github.com/google-deepmind/mujoco) | Apache-2.0 | `app/gear_sonic_deploy/scripts/x2_mujoco_ros_bridge.py`、`app/gear_sonic/scripts/eval_x2_mujoco.py` | 为移动和全身遥操作提供本地仿真，通过 ROS 2 桥接关节命令与仿真状态。 |
| Omnihand-2025-SDK（AgiBot 内部仓库，未公开） | MulanPSL-2.0 | `app/gear_sonic/data/assets/robot_description/omnihand/` | 上游 URDF 清理后使用，清理项与固定提交见[该目录 README](app/gear_sonic/data/assets/robot_description/omnihand/README.md) |
| [灵犀 X2 官方 SDK](https://x2-aimdk.agibot.com/) | 见 SDK | `runtime/src/aimdk_msgs/` | 消息子集按 AimDK 定义裁剪，来源提交与哈希见 `runtime/AIMDK_MSGS.lock.json` |

机器人本体描述（`X2_URDF-v1.3.0`）和网格从[灵犀 X2 官网](https://x2-aimdk.agibot.com/)获取，随 `ASSETS.lock.json` 校验。

Python 运行依赖（NumPy、SciPy、PyZMQ、PyYAML、joblib、msgpack、empy、MuJoCo、ONNX Runtime、XRoboToolkit SDK、PyTorch CPU）
由 `tools/install-python.sh` 从 PyPI 与 PyTorch 官方源安装，版本在脚本中固定。

### 随包资产与模型

下表列出随发布文件一起分发、或按锁文件固定下载的四类资产。全部条目及逐文件 SHA-256 记录在
[`ASSETS.lock.json`](ASSETS.lock.json)。SONIC 45K-dual 和 KPlanner 的 ONNX 权重不随源码分发；执行 `./bin/sonic models` 会从固定版本下载缺失的模型，并校验两个模型的 SHA-256。

| 资产 | 位置 | 大小与校验 | 来源 |
| --- | --- | --- | --- |
| 操作端资源归档 | `assets/sonic-x2-operator-resources-1.0.2.tar.xz` | 42,127,396 B，sha256 `d8270e37…`；含 58 个 STL 与 19 个 WAV | 网格取自灵犀 X2 官方 URDF 包 `X2_URDF-v1.3.0.zip`（见 [AimDK SDK 与 URDF 来源](https://x2-aimdk.agibot.com/zh-cn/latest/get_sdk/index.html)；旧版直链未能核实），OmniHand 部分见[本地来源说明](app/gear_sonic/data/assets/robot_description/omnihand/README.md)；提示音由上游 [`gen_pico_audio_cues.py`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/main/gear_sonic/scripts/gen_pico_audio_cues.py) 生成 |
| PC2 ONNX Runtime 预编译包 | `assets/pc2/onnxruntime-cpu/` | C++ 1.16.3：6,251,265 B，sha256 `784dbef9…`；Python 3.10 wheel 1.23.2：15,219,883 B，sha256 `8f7d1fe0…`；另有 `SHA256SUMS` | C++ 包来自 [onnxruntime v1.16.3 release](https://github.com/microsoft/onnxruntime/releases/download/v1.16.3/onnxruntime-linux-aarch64-1.16.3.tgz)；wheel 来自 [PyPI onnxruntime 1.23.2](https://pypi.org/project/onnxruntime/1.23.2/#files) |
| SONIC 45K-dual 策略 | `app/policies/x2_sonic_v16ft8_45000_dual.onnx`（按锁文件下载） | 77,064,707 B，sha256 `572d9fe6…`，md5 `09d7b697…`；观测 2511 维、动作 31 维 | 从上游 GitHub 固定提交 `29066c7` 下载，详见 [v16ft8 45000 导出清单](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/29066c7ca41126ad5299f0515fbb01d9f982bb65/gear_sonic_deploy/models/x2_sonic_v16ft8_45000.manifest.txt)；权重许可见[第三方声明](THIRD_PARTY_NOTICES-cn.md)第 2 节 |
| Pico Locomotion 的 KPlanner 模型 | `app/planner_stack/models/planner_onnx/x2_planner_template.onnx`（按锁文件下载）、`x2_planner_primitives.pkl`、`kplanner_idle_anchor_g1teleop_v3_roll0.pkl` | 模板图 735,669,323 B，sha256 `e0c95242…`；primitives 211,692 B，锚点 583 B，随包校验 | 模板图来自 [TinkerBuggy 模型页](https://huggingface.co/tinkerbuggy/sonic-x2) 固定修订 `f576dd02` 的 `kplanner_onnx/`；primitives 与锚点由上游 [`build_x2_planner_primitives.py`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/main/gear_sonic/scripts/build_x2_planner_primitives.py) 生成 |

`app/data/idle_stand.x2m2` 与 `app/gear_sonic/data/human/human_joints_info.pkl` 同样随包提供，
记录在 `ASSETS.lock.json` 的 `common-resources` 条目中。
