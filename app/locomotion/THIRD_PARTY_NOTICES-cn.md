# 第三方声明

组件、许可类型和上游地址的完整对应表见 [英文清单](THIRD_PARTY_NOTICES.md)。本仓库适配 NVIDIA GEAR-SONIC/GR00T Whole-Body Control，使用 MuJoCo、ONNX Runtime、ROS 2 和 AimDK 等依赖，各组件保留原有许可。

重定向所用的 Unitree G1 MJCF（`g1.xml`）从 [MuJoCo Menagerie 固定提交](https://github.com/google-deepmind/mujoco_menagerie/tree/98a70c569c4c1b6da467a20012f766ee1f8dc521/unitree_g1)下载，由 Unitree Robotics 按 [BSD 3-Clause](https://github.com/google-deepmind/mujoco_menagerie/blob/98a70c569c4c1b6da467a20012f766ee1f8dc521/unitree_g1/LICENSE) 授权。G1 网格来自 Unitree ROS 仓库，网格的许可和署名仍待核对。

本版为内部发布候选。自有 X2 代码许可、精确模型版本及机器人几何资源的分发授权尚待确认。模型、SDK、网格和预编译运行库没有随源码打包。既有 Sonic 许可声明单独保留在 `licenses/`，不能据此推定所有 X2 新增代码已获同一授权。
