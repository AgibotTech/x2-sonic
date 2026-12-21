# SONIC 遥操作 · 灵犀 X2 T2D5

[English](README.md)

SONIC 适配灵犀 X2 T2D5（X2 T2.5）。使用 Pico 头显、手柄和身体追踪器，可在操作电脑体验 MuJoCo 仿真，或在完成部署后遥操作实机。

## 目录

1. [功能说明](#1-功能说明)
2. [运行平台](#2-运行平台)
3. [上游项目与改编说明](#3-上游项目与改编说明)
4. [文档](#4-文档)
5. [许可证](#5-许可证)

## 1. 功能说明

- **本地仿真**：操作电脑接收 Pico 数据并运行 MuJoCo，无需连接机器人。
- **实机遥操作**：全身遥操作时，Pico 通过 XRoboToolkit 发送 SMPL 人体数据，由 SONIC 45K-dual 双头 Tracker 直接跟踪。切换到 Pico 的 Locomotion 模式后，KPlanner 使用 `x2_planner_template.onnx` 生成 X2 参考动作，再交给同一个 Tracker。 实机的 Tracker 运行在 PC2，PC1 运行厂商运动控制器和硬件接口（MC/HAL）。

[![SONIC 灵犀 X2 遥操作演示](docs/assets/demo-cover.png)](docs/assets/demo.mp4)

点击封面播放演示视频。

### VR 设备与软件

- **设备：** 推荐 Pico 4，也支持 Pico 4 Ultra。准备配套手柄和 PICO Motion Tracker 身体追踪器；只有头显和手柄无法使用 **Full body** 全身追踪。
- **头显软件：** 从 [XRoboToolkit Unity Client v1.1.1 发布页](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1) 下载并安装 `XRoboToolkit-PICO-1.1.1.apk`。普通包不兼容时改用 `XRoboToolkit-PICO-1.1.1-SDK29.apk`，无需下载 `.unitypackage`。
- **操作电脑软件：** 运行 `./app/gear_sonic/install.sh` 时会安装 XRoboToolkit PC Service，无需单独安装。将头显和操作电脑接入同一局域网，并在头显的 **PC Service** 中填写操作电脑 IP（不是机器人 PC2 的 IP）。

安装、连接和全身标定步骤见 [Pico 连接和校准](docs/cn/getting-started.md#41-连接和校准-pico)。键盘步态路线不需要 VR 设备。

## 2. 运行平台

| 环境 | 要求 |
| --- | --- |
| 操作电脑 | Ubuntu 22.04 x86_64、Python 3.10、ROS 2 Humble。仿真窗口需要图形桌面。 |
| 机器人 PC2 | ARM64 Jetson、JetPack 6.2 / L4T R36.4.3。在 Podman 容器内编译，复用设备的 ROS 2 Humble。 |

当前源码部署流程仍待两端编译和运行验收。

## 3. 上游项目与改编说明

本模块在 NVIDIA GEAR-SONIC（`GR00T-WholeBodyControl`）基础上适配灵犀 X2 T2D5，
改动集中在机器人描述与关节顺序、X2 规划器与部署栈、AimDK 通信接入和 MuJoCo 仿真播放。
各组件的许可原文与逐项说明见[第三方声明](THIRD_PARTY_NOTICES-cn.md)。

| 上游项目 | 许可 | 在本模块中的位置 | 本项目怎么用 |
| --- | --- | --- | --- |
| [GEAR-SONIC / GR00T-WholeBodyControl](https://github.com/NVlabs/GR00T-WholeBodyControl) | Apache-2.0 | `app/gear_sonic/`（遥操与移动任务架构参考栈）、`app/gear_sonic_deploy/`（C++ 部署栈） | 复用上游遥操与部署代码，适配 X2 的 31 个策略关节、`isaaclab_to_mujoco` 映射、机器人配置及 AimDK 本体状态输入。 |
| [SONIC 论文与项目页](https://nvlabs.github.io/GEAR-SONIC/) | — | 方法说明 | 策略结构与观测维度依据该方法，本仓库不复现训练流程 |
| [IsaacLab](https://github.com/isaac-sim/IsaacLab) | BSD-3-Clause | `app/gear_sonic/isaac_utils/`、观测布局 | 沿用其 `CircularBuffer` 时序语义、rotation 工具与「temporal-axis reshape」观测布局 |
| [TinkerBuggy 模型页](https://huggingface.co/tinkerbuggy/sonic-x2) | 保留全部权利 | KPlanner ONNX 权重（`ASSETS.lock.json` 固定修订） | 按锁文件从固定修订下载，经 SHA-256 校验后原样使用。 |
| [SONIC X2](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/tree/29066c7ca41126ad5299f0515fbb01d9f982bb65) | NVIDIA Open Model License | SONIC 45K-dual Tracker | 直接使用 SONIC X2 项目训练好的 Tracker 模型。 |
| [XRoboToolkit SDK](https://github.com/XR-Robotics/XRoboToolkit-PC-Service) | MIT | `app/gear_sonic/scripts/live_pico_smpl_teleop.py`、`xrobotoolkit-sdk` | 读取 Pico 身体姿态与控制器输入；Unity 客户端用 [XRoboToolkit-Unity-Client](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client) |
| [cnpy](https://github.com/rogersce/cnpy) | MIT | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/cnpy.h` | 原样引入，读取 `.npy`/`.npz` 观测数据 |
| [xml.h](https://github.com/mrvladus/xml.h) | MIT | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/xml.h` | 原样引入的 header-only XML 解析 |
| [Kornia](https://github.com/kornia/kornia) | Apache-2.0 | `app/gear_sonic/trl/utils/kornia_transform.py` | 派生旋转与四元数转换函数，源码中标注来源；上游版本与版权声明仍在核对 |
| [ONNX Runtime](https://github.com/microsoft/onnxruntime) | MIT | `app/gear_sonic/install.sh`、`tools/install-python.sh`、`assets/pc2/onnxruntime-cpu/` | 操作端 x86_64 的 C++ 1.23.2 在安装时下载；PC2 使用随包的 aarch64 C++ 1.16.3 与 Python 3.10 wheel 1.23.2 |
| [MuJoCo](https://github.com/google-deepmind/mujoco) | Apache-2.0 | `app/gear_sonic_deploy/scripts/x2_mujoco_ros_bridge.py`、`app/gear_sonic/scripts/eval_x2_mujoco.py` | 本地仿真引擎与关节状态/命令桥接 |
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
| 操作端资源归档 | `assets/sonic-x2-operator-resources-1.0.2.tar.xz` | 42,127,396 B，sha256 `d8270e37…`；含 58 个 STL 与 19 个 WAV | 网格取自灵犀 X2 官方 URDF 包 [`X2_URDF-v1.3.0.zip`](https://x2-aimdk.agibot.com/en/latest/_downloads/2ffc9785259556f409e385974a7a0461/X2_URDF-v1.3.0.zip)，OmniHand 部分见[本地来源说明](app/gear_sonic/data/assets/robot_description/omnihand/README.md)；提示音由上游 [`gen_pico_audio_cues.py`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/main/gear_sonic/scripts/gen_pico_audio_cues.py) 生成 |
| PC2 ONNX Runtime 预编译包 | `assets/pc2/onnxruntime-cpu/` | C++ 1.16.3：6,251,265 B，sha256 `784dbef9…`；Python 3.10 wheel 1.23.2：15,219,883 B，sha256 `8f7d1fe0…`；另有 `SHA256SUMS` | C++ 包来自 [onnxruntime v1.16.3 release](https://github.com/microsoft/onnxruntime/releases/download/v1.16.3/onnxruntime-linux-aarch64-1.16.3.tgz)；wheel 来自 [PyPI onnxruntime 1.23.2](https://pypi.org/project/onnxruntime/1.23.2/#files) |
| SONIC 45K-dual 策略 | `app/policies/x2_sonic_v16ft8_45000_dual.onnx`（按锁文件下载） | 77,064,707 B，sha256 `572d9fe6…`，md5 `09d7b697…`；观测 2511 维、动作 31 维 | 从上游 GitHub 固定提交 `29066c7` 下载，详见 [v16ft8 45000 导出清单](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/29066c7ca41126ad5299f0515fbb01d9f982bb65/gear_sonic_deploy/models/x2_sonic_v16ft8_45000.manifest.txt)；权重许可见[第三方声明](THIRD_PARTY_NOTICES-cn.md)第 2 节 |
| Pico Locomotion 的 KPlanner 模型 | `app/planner_stack/models/planner_onnx/x2_planner_template.onnx`（按锁文件下载）、`x2_planner_primitives.pkl`、`kplanner_idle_anchor_g1teleop_v3_roll0.pkl` | 模板图 735,669,323 B，sha256 `e0c95242…`；primitives 211,692 B，锚点 583 B，随包校验 | 模板图来自 [TinkerBuggy 模型页](https://huggingface.co/tinkerbuggy/sonic-x2) 固定修订 `f576dd02` 的 `kplanner_onnx/`；primitives 与锚点由上游 [`build_x2_planner_primitives.py`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/main/gear_sonic/scripts/build_x2_planner_primitives.py) 生成 |

`app/data/idle_stand.x2m2` 与 `app/gear_sonic/data/human/human_joints_info.pkl` 同样随包提供，
记录在 `ASSETS.lock.json` 的 `common-resources` 条目中。

## 4. 文档

- 先完成桌面仿真。[快速开始](docs/cn/getting-started.md)
- 仿真通过后，按需查看 Pico 和键盘步态的实机部署流程。[PC2 部署](docs/cn/getting-started.md#5-pc2-实机部署与预检)
- 查看 Pico 遥操作方式和启动参数。[使用示例](docs/cn/usage-examples.md)
- [接口参考](docs/cn/interfaces.md) — 配置、通信和消息接口
- [架构说明](docs/cn/architecture.md) — 模块分工与数据流
- [常见问题](docs/cn/faq.md) — Pico、仿真和实机排查

## 5. 许可证

现有 Pico 路线的代码和文档采用[木兰宽松许可证第 2 版](LICENSE)。第三方组件和模型适用各自的许可，详见[第三方声明](THIRD_PARTY_NOTICES-cn.md)。
