# 第三方声明

[English](THIRD_PARTY_NOTICES.md)

## 目录

1. [组件](#1-组件)
2. [模型权重](#2-模型权重)
3. [cnpy MIT 许可](#3-cnpy-mit-许可)

## 1. 组件

SONIC 项目自身贡献使用根目录的木兰宽松许可证第 2 版。第三方源码和单独下载的依赖保留各自的许可证与声明。步态候选的自有贡献仍待权利方确定许可。见步态模块的[许可状态](app/locomotion/LICENSE-cn.md)和[第三方声明](app/locomotion/THIRD_PARTY_NOTICES-cn.md)。

| 组件 | 位置或来源 | 许可说明 |
| --- | --- | --- |
| [cnpy](https://github.com/rogersce/cnpy) | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/cnpy.h` | MIT，Carl Rogers，2011。英文版声明保留许可原文。 |
| [xml.h](https://github.com/mrvladus/xml.h) | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/xml.h` | MIT，Vlad Krupinskii，2024–2025。原文位于文件头。 |
| [XRoboToolkit SDK](https://github.com/XR-Robotics/XRoboToolkit-PC-Service) | 独立安装的运行时依赖 | MIT，XR Robotics，2025。见[许可证原文](baseline/XRoboToolkit-SDK-LICENSE)。 |
| AimDK 消息子集 | `runtime/src/aimdk_msgs/` | `package.xml` 声明 MulanPSL-2.0。来源提交和哈希见 `runtime/AIMDK_MSGS.lock.json`。 |
| 机器人描述 | `app/gear_sonic/data/assets/robot_description/` | Omnihand 部分派生自 AgiBot 的 Omnihand-2025-SDK（MulanPSL-2.0，内部仓库未公开，固定提交与清理项见该目录 README）；X2 Ultra URDF 与网格从[灵犀 X2 官网](https://x2-aimdk.agibot.com/)单独下载。 |

派生自 [Kornia](https://github.com/kornia/kornia) 的变换模块在源码中标明来源。公开发布前仍需核对上游版本、版权和许可声明。应用资源记录在 `ASSETS.lock.json`。

本源码仓库不包含运行时二进制库。发布归档保留各组件的许可文件。应用资源与模型来源记录在 `ASSETS.lock.json`。

PC2 CPU 依赖包含 [ONNX Runtime](https://github.com/microsoft/onnxruntime) 官方发布包（MIT），操作端仿真使用 [MuJoCo](https://github.com/google-deepmind/mujoco)（Apache-2.0）。许可证与第三方声明保留在原始包中。

## 2. 模型权重

模型权重不适用本项目的木兰宽松许可证第 2 版。下列权重的使用、托管及再分发授权需分别核实；可公开下载并不代表可上传到 Git LFS 或公开仓库。

| 文件 | 上游固定版本 | 用途 |
| --- | --- | --- |
| `app/models/planner_sonic.onnx` | [NVIDIA GEAR-SONIC `6733128`](https://huggingface.co/nvidia/GEAR-SONIC/tree/6733128a3d8a523b1418b06bca3cdf61c8b0987f) | Pico 摇杆和键盘共用的 G1 Planner |
| `app/models/x2_sonic_v16ft8_45000_dual.onnx` | [GR00T-WholeBodyControl-X2 `29066c7`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/tree/29066c7ca41126ad5299f0515fbb01d9f982bb65/gear_sonic_deploy/models) | Pico 双头 Tracker（全身 SMPL／姿态参考） |
| `app/models/x2_sonic_v16ft8_45000_g1.onnx` | [GR00T-WholeBodyControl-X2 `29066c7`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/tree/29066c7ca41126ad5299f0515fbb01d9f982bb65/gear_sonic_deploy/models) | 键盘步态的 X2 Tracker，不是 G1 Planner |

大小和 SHA-256 见 `ASSETS.lock.json` 和 `app/locomotion/resources.lock.json`。

## 3. cnpy MIT 许可

Copyright (C) 2011 Carl Rogers。完整许可原文见[英文第三方声明](THIRD_PARTY_NOTICES.md#3-cnpy-mit-license)。
