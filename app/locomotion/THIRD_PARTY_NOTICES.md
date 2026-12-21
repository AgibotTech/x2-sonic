# Third-party notices

This is a private release candidate. The license of original X2 contributions and the redistribution status of the exact models/assets remain under review. No third-party component is relicensed by this repository.

| Component | License / review status | Upstream | Use in this module |
| --- | --- | --- | --- |
| NVIDIA GEAR-SONIC / GR00T Whole-Body Control | Apache-2.0 for upstream source | [GitHub](https://github.com/NVlabs/GR00T-WholeBodyControl) | Adapted planner/deployment utilities; retained notice in `licenses/` |
| NVIDIA GEAR-SONIC weights | NVIDIA Open Model License | [Model repository](https://huggingface.co/nvidia/GEAR-SONIC) | External G1 Planner; exact public file revision to be verified |
| X2 SONIC models | Upstream model terms plus X2 derivative terms to confirm | [X2 model repository](https://huggingface.co/tinkerbuggy/sonic-x2) | External Tracker weights; not bundled |
| Unitree G1 MJCF (`g1.xml`) | [BSD 3-Clause, Unitree Robotics](https://github.com/google-deepmind/mujoco_menagerie/blob/98a70c569c4c1b6da467a20012f766ee1f8dc521/unitree_g1/LICENSE) | [MuJoCo Menagerie, pinned revision](https://github.com/google-deepmind/mujoco_menagerie/tree/98a70c569c4c1b6da467a20012f766ee1f8dc521/unitree_g1) | Downloaded for retargeting |
| Unitree G1 meshes | Exact asset license/attribution to confirm | [Unitree robot descriptions](https://github.com/unitreerobotics/unitree_ros) | Downloaded for retargeting |
| X2 descriptions | Local description metadata says MIT; confirm the complete asset grant | [AgiBot](https://www.agibot.com/) | External robot geometry; not bundled |
| AimDK | Official SDK distribution terms; not relicensed here | [Official documentation](https://x2-aimdk.agibot.com) | External complete HAL interfaces; target 1.2 |
| ROS 2 rclcpp / rclpy / common interfaces | Apache-2.0; dependencies retain their own notices | [ROS 2](https://docs.ros.org/en/humble/) | External transport/runtime |
| MuJoCo | Apache-2.0 | [GitHub](https://github.com/google-deepmind/mujoco) | External physics, geometry and IK runtime |
| ONNX Runtime | MIT | [GitHub](https://github.com/microsoft/onnxruntime) | External Python and C++ inference runtime |
| NumPy | BSD-3-Clause | [NumPy](https://numpy.org/) | External numerical dependency |
| SciPy | BSD-3-Clause | [SciPy](https://scipy.org/) | External numerical dependency |
| PyYAML | MIT | [PyYAML](https://pyyaml.org/) | External configuration dependency |
| PyZMQ | BSD-3-Clause | [GitHub](https://github.com/zeromq/pyzmq) | External Python transport |
| ZeroMQ libzmq | MPL-2.0 | [GitHub](https://github.com/zeromq/libzmq) | External C++ transport |
| cppzmq | MIT | [GitHub](https://github.com/zeromq/cppzmq) | External C++ bindings |
| nlohmann/json | MIT | [GitHub](https://github.com/nlohmann/json) | External C++ JSON headers |
| threadpoolctl | BSD-3-Clause | [GitHub](https://github.com/joblib/threadpoolctl) | External numerical thread controls |
| joblib | BSD-3-Clause | [GitHub](https://github.com/joblib/joblib) | External evaluation utility |
| PyTorch | BSD-3-Clause with additional component notices | [PyTorch](https://pytorch.org/) | Original simulation evaluation dependency; separate installation |

This file lists components, license names and upstream sources; it does not reproduce their complete licenses. The inherited Sonic license notice is separately preserved because upstream attribution must remain available. A final release must replace pending entries with reviewed file/revision-specific conclusions.
