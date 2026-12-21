# SONIC Teleoperation for AgiBot X2 T2D5

[简体中文](README-cn.md)

SONIC supports the AgiBot X2 T2D5 (X2 T2.5). Use a Pico headset, controllers, and body trackers to try local MuJoCo simulation or teleoperate the physical robot after setup.

## Contents

1. [What it does](#1-what-it-does)
2. [Supported platforms](#2-supported-platforms)
3. [Upstream projects and adaptations](#3-upstream-projects-and-adaptations)
4. [Documentation](#4-documentation)
5. [Licenses](#5-licenses)

## 1. What it does

- **Local simulation.** The operator PC receives Pico data and runs MuJoCo without a robot connection.
- **Real-robot teleoperation.** In whole-body teleoperation, Pico sends SMPL body data through XRoboToolkit for the SONIC 45K-dual Tracker to follow directly. In Pico Locomotion mode, KPlanner uses `x2_planner_template.onnx` to generate X2 motion references for the same Tracker. On the real robot, the Tracker runs on PC2. PC1 runs the vendor motion controller and hardware interface (MC/HAL).

[![SONIC teleoperation demo for AgiBot X2](docs/assets/demo-cover.png)](docs/assets/demo.mp4)

Click the cover image to play the demo video.

### VR hardware and software

- **Hardware:** Pico 4 is recommended; Pico 4 Ultra is also supported. Use the matching controllers and PICO Motion Trackers. The headset and controllers alone do not provide **Full body** tracking.
- **Headset software:** Download and install `XRoboToolkit-PICO-1.1.1.apk` from the [XRoboToolkit Unity Client v1.1.1 release](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1). If the standard APK is incompatible, use `XRoboToolkit-PICO-1.1.1-SDK29.apk`. The `.unitypackage` is not needed.
- **Operator PC software:** `./app/gear_sonic/install.sh` installs XRoboToolkit PC Service; no separate installation is needed. Connect the headset and the operator PC to the same LAN, then enter the operator PC's IP address (not the robot PC2 address) in **PC Service** on the headset.

See [Connect and calibrate Pico](docs/en/getting-started.md#41-connect-and-calibrate-pico) for installation, connection, and full-body calibration. Keyboard locomotion does not require VR hardware.

## 2. Supported platforms

| Environment | Requirements |
| --- | --- |
| Operator PC | Ubuntu 22.04 x86_64, Python 3.10, and ROS 2 Humble. The simulation window needs a graphical desktop. |
| Robot PC2 | ARM64 Jetson with JetPack 6.2 / L4T R36.4.3. Build inside Podman using the robot's existing ROS 2 Humble installation. |

Build and runtime verification for the source deployment workflow is still pending on both platforms.

## 3. Upstream projects and adaptations

This module adapts NVIDIA GEAR-SONIC (`GR00T-WholeBodyControl`) to the AgiBot X2 T2D5. The changes centre on
the robot description and joint order, the X2 planner and deploy stack, AimDK communication, and MuJoCo
simulation playback. License texts and per-component notes are in the [third-party notices](THIRD_PARTY_NOTICES.md).

| Upstream project | License | Where it is used | How we use it |
| --- | --- | --- | --- |
| [GEAR-SONIC / GR00T-WholeBodyControl](https://github.com/NVlabs/GR00T-WholeBodyControl) | Apache-2.0 | `app/gear_sonic/` (reference stack for teleoperation and locomotion tasks), `app/gear_sonic_deploy/` (C++ deploy stack) | Reuses upstream teleoperation and deployment code, adapting the 31 policy joints, `isaaclab_to_mujoco` mapping, robot configuration, and AimDK proprioceptive inputs for X2. |
| [SONIC paper and project page](https://nvlabs.github.io/GEAR-SONIC/) | — | Method reference | Policy structure and observation dimensions follow the method; this repository does not reproduce the training pipeline |
| [IsaacLab](https://github.com/isaac-sim/IsaacLab) | BSD-3-Clause | `app/gear_sonic/isaac_utils/`, observation layout | Keeps the `CircularBuffer` temporal semantics, rotation utilities, and the "temporal-axis reshape" observation layout |
| [TinkerBuggy model page](https://huggingface.co/tinkerbuggy/sonic-x2) | All rights reserved | KPlanner ONNX weights (revision pinned in `ASSETS.lock.json`) | Downloaded from the revision pinned in the lockfile, verified with SHA-256, and used without modification. |
| [SONIC X2](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/tree/29066c7ca41126ad5299f0515fbb01d9f982bb65) | NVIDIA Open Model License | SONIC 45K-dual Tracker | Uses the Tracker model trained by the SONIC X2 project as-is. |
| [XRoboToolkit SDK](https://github.com/XR-Robotics/XRoboToolkit-PC-Service) | MIT | `app/gear_sonic/scripts/live_pico_smpl_teleop.py`, `xrobotoolkit-sdk` | Reads Pico body poses and controller input; the headset client is [XRoboToolkit-Unity-Client](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client) |
| [cnpy](https://github.com/rogersce/cnpy) | MIT | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/cnpy.h` | Vendored verbatim for reading `.npy`/`.npz` observation data |
| [xml.h](https://github.com/mrvladus/xml.h) | MIT | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/xml.h` | Vendored header-only XML parser |
| [Kornia](https://github.com/kornia/kornia) | Apache-2.0 | `app/gear_sonic/trl/utils/kornia_transform.py` | Derived rotation and quaternion conversions; the source notes the origin, and the exact upstream revision and copyright notice are still under review |
| [ONNX Runtime](https://github.com/microsoft/onnxruntime) | MIT | `app/gear_sonic/install.sh`, `tools/install-python.sh`, `assets/pc2/onnxruntime-cpu/` | The operator PC downloads x86_64 C++ 1.23.2 at install time; PC2 uses the bundled aarch64 C++ 1.16.3 and the Python 3.10 wheel 1.23.2 |
| [MuJoCo](https://github.com/google-deepmind/mujoco) | Apache-2.0 | `app/gear_sonic_deploy/scripts/x2_mujoco_ros_bridge.py`, `app/gear_sonic/scripts/eval_x2_mujoco.py` | Local simulation engine and joint state/command bridge |
| Omnihand-2025-SDK (internal AgiBot repository, not public) | MulanPSL-2.0 | `app/gear_sonic/data/assets/robot_description/omnihand/` | Uses the upstream URDFs after cleanup; see [that directory's README](app/gear_sonic/data/assets/robot_description/omnihand/README.md) for the cleanup list and pinned commit |
| [AgiBot X2 official SDK](https://x2-aimdk.agibot.com/) | See the SDK | `runtime/src/aimdk_msgs/` | Message subset trimmed from the AimDK definitions; source commits and hashes are in `runtime/AIMDK_MSGS.lock.json` |

The robot description (`X2_URDF-v1.3.0`) and meshes come from the [AgiBot X2 site](https://x2-aimdk.agibot.com/)
and are verified against `ASSETS.lock.json`.

Python runtime dependencies (NumPy, SciPy, PyZMQ, PyYAML, joblib, msgpack, empy, MuJoCo, ONNX Runtime,
XRoboToolkit SDK, PyTorch CPU) are installed by `tools/install-python.sh` from PyPI and the official PyTorch
index, with versions pinned in that script.

### Bundled and downloaded assets

The table lists the four kinds of assets shipped with the release files or downloaded at a pinned revision.
Every entry and per-file SHA-256 is recorded in [`ASSETS.lock.json`](ASSETS.lock.json). The SONIC 45K-dual and
KPlanner ONNX weights are not distributed with the source. Run `./bin/sonic models` to download any missing
models at their pinned revisions and verify both models against their SHA-256 checksums.

| Asset | Location | Size and checksum | Source |
| --- | --- | --- | --- |
| Operator resource archive | `assets/sonic-x2-operator-resources-1.0.2.tar.xz` | 42,127,396 B, sha256 `d8270e37…`; 58 STL meshes and 19 WAV cues | Meshes come from the official X2 URDF package [`X2_URDF-v1.3.0.zip`](https://x2-aimdk.agibot.com/en/latest/_downloads/2ffc9785259556f409e385974a7a0461/X2_URDF-v1.3.0.zip); see the [local provenance note](app/gear_sonic/data/assets/robot_description/omnihand/README.md) for the OmniHand parts; the cues are generated by the upstream [`gen_pico_audio_cues.py`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/main/gear_sonic/scripts/gen_pico_audio_cues.py) |
| PC2 ONNX Runtime bundles | `assets/pc2/onnxruntime-cpu/` | C++ 1.16.3: 6,251,265 B, sha256 `784dbef9…`; Python 3.10 wheel 1.23.2: 15,219,883 B, sha256 `8f7d1fe0…`; plus `SHA256SUMS` | The C++ package is from the [onnxruntime v1.16.3 release](https://github.com/microsoft/onnxruntime/releases/download/v1.16.3/onnxruntime-linux-aarch64-1.16.3.tgz); the wheel is from [PyPI onnxruntime 1.23.2](https://pypi.org/project/onnxruntime/1.23.2/#files) |
| SONIC 45K-dual policy | `app/policies/x2_sonic_v16ft8_45000_dual.onnx` (downloaded at the pinned revision) | 77,064,707 B, sha256 `572d9fe6…`, md5 `09d7b697…`; 2511-D observation, 31-D action | Downloaded from the upstream GitHub repository at commit `29066c7`; see the [v16ft8 45000 export manifest](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/29066c7ca41126ad5299f0515fbb01d9f982bb65/gear_sonic_deploy/models/x2_sonic_v16ft8_45000.manifest.txt) and section 2 of the [third-party notices](THIRD_PARTY_NOTICES.md) for the weights license |
| KPlanner models for Pico Locomotion | `app/planner_stack/models/planner_onnx/x2_planner_template.onnx` (downloaded at the pinned revision), `x2_planner_primitives.pkl`, `kplanner_idle_anchor_g1teleop_v3_roll0.pkl` | Template graph 735,669,323 B, sha256 `e0c95242…`; primitives 211,692 B and anchor 583 B, verified from the bundle | The template graph comes from `kplanner_onnx/` at revision `f576dd02` on the [TinkerBuggy model page](https://huggingface.co/tinkerbuggy/sonic-x2); primitives and anchor are generated by the upstream [`build_x2_planner_primitives.py`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/main/gear_sonic/scripts/build_x2_planner_primitives.py) |

`app/data/idle_stand.x2m2` and `app/gear_sonic/data/human/human_joints_info.pkl` ship with the release as well
and are recorded under the `common-resources` entry in `ASSETS.lock.json`.

## 4. Documentation

- Start with desktop simulation. [Getting started](docs/en/getting-started.md)
- For hardware setup after simulation, follow the PC2 deployment steps for Pico or keyboard locomotion. [PC2 deployment](docs/en/getting-started.md#5-pc2-deployment-and-preflight)
- Explore Pico controls and startup options. [Usage examples](docs/en/usage-examples.md)
- [Interfaces](docs/en/interfaces.md) — Configuration, communication, and message interfaces
- [Architecture](docs/en/architecture.md) — Component responsibilities and data flow
- [FAQ](docs/en/faq.md) — Troubleshooting Pico, simulation, and real-robot operation

## 5. Licenses

The Pico project code and documentation use [Mulan PSL v2](LICENSE). See the [third-party notices](THIRD_PARTY_NOTICES.md) for separate terms covering dependencies and models.
