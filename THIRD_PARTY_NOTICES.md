# Third-party notices

[简体中文](THIRD_PARTY_NOTICES-cn.md)

## Contents

1. [Components](#1-components)
2. [Model weights](#2-model-weights)
3. [cnpy MIT license](#3-cnpy-mit-license)

## 1. Components

The repository-root Mulan PSL v2 covers SONIC project contributions. Third-party source and separately downloaded dependencies retain their own licenses and notices. The rights holder has yet to choose a license for original locomotion contributions. See the module's [license status](app/locomotion/LICENSE) and [third-party notices](app/locomotion/THIRD_PARTY_NOTICES.md).

| Component | Location or source | License notice |
| --- | --- | --- |
| [cnpy](https://github.com/rogersce/cnpy) | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/cnpy.h` | MIT; Carl Rogers, 2011. Full terms are reproduced below. |
| [xml.h](https://github.com/mrvladus/xml.h) | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/xml.h` | MIT; Vlad Krupinskii, 2024–2025. Full terms remain in the file header. |
| [XRoboToolkit SDK](https://github.com/XR-Robotics/XRoboToolkit-PC-Service) | Separately installed runtime dependency | MIT; XR Robotics, 2025. See [the preserved license](baseline/XRoboToolkit-SDK-LICENSE). |
| AimDK message subset | `runtime/src/aimdk_msgs/` | MulanPSL-2.0 as declared in `package.xml`; pinned source commits and hashes are in `runtime/AIMDK_MSGS.lock.json`. |
| Robot descriptions | `app/gear_sonic/data/assets/robot_description/` | The Omnihand part derives from AgiBot's Omnihand-2025-SDK (MulanPSL-2.0, an internal repository that is not public; the pinned commit and cleanup list are in that directory's README); the X2 Ultra URDF and meshes are downloaded separately from the [AgiBot X2 site](https://x2-aimdk.agibot.com/). |

The [Kornia](https://github.com/kornia/kornia)-derived transformation modules identify their origin in their file docstrings. Their exact upstream revision and associated copyright/license notices need to be recorded as part of the public-release review.

Runtime binary libraries are excluded from this source repository. Their release archives retain their component license files. `ASSETS.lock.json` records application resources and model sources.

The PC2 CPU bundle includes official [ONNX Runtime](https://github.com/microsoft/onnxruntime) releases (MIT), and the operator-side simulation uses [MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0). License and third-party notices are included in the original archives.

## 2. Model weights

Model weights are not covered by this project’s Mulan PSL v2. Verify use, hosting, and redistribution rights separately; public availability does not authorize uploading to Git LFS or a public repository.

| File | Pinned upstream revision | Role |
| --- | --- | --- |
| `app/models/planner_sonic.onnx` | [NVIDIA GEAR-SONIC `6733128`](https://huggingface.co/nvidia/GEAR-SONIC/tree/6733128a3d8a523b1418b06bca3cdf61c8b0987f) | G1 Planner shared by Pico joystick and keyboard |
| `app/models/x2_sonic_v16ft8_45000_dual.onnx` | [GR00T-WholeBodyControl-X2 `29066c7`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/tree/29066c7ca41126ad5299f0515fbb01d9f982bb65/gear_sonic_deploy/models) | Pico dual-head Tracker (whole-body SMPL / pose reference) |
| `app/models/x2_sonic_v16ft8_45000_g1.onnx` | [GR00T-WholeBodyControl-X2 `29066c7`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/tree/29066c7ca41126ad5299f0515fbb01d9f982bb65/gear_sonic_deploy/models) | X2 keyboard Tracker, not the G1 Planner |

Sizes and SHA-256 values are recorded in `ASSETS.lock.json` and `app/locomotion/resources.lock.json`.

## 3. cnpy MIT license

Copyright (C) 2011 Carl Rogers

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.
