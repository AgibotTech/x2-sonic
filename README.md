# SONIC Motion Control for AgiBot X2 T2D5

[简体中文](README-cn.md)

## Contents

1. [Project overview](#1-project-overview)
2. [What it does](#2-what-it-does)
3. [Supported platforms](#3-supported-platforms)
4. [Documentation](#4-documentation)
5. [Licenses](#5-licenses)
6. [Upstream dependencies and bundled assets](#6-upstream-dependencies-and-bundled-assets)

## 1. Project overview

Use a Pico headset and controllers to move an AgiBot X2 T2D5 with the joysticks or have it follow your whole-body movements. Start with [Pico desktop simulation](docs/en/getting-started.md): you can see a virtual X2 respond in MuJoCo, a physics simulator, without connecting a robot. Keyboard and ROS locomotion are still release candidates, not validated quick-start routes.

The project builds on [NVIDIA SONIC](https://github.com/NVlabs/GR00T-WholeBodyControl) deployment code and reuses X2 models from the community project [SONIC X2](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2). It adds hardware deployment for this X2, joint controller tuning, and desktop simulation. Below, the Planner generates reference movements; the Tracker turns them into joint targets.

- **Locomotion** supports Pico joystick and keyboard control. With Pico, SONIC X2’s KPlanner generates X2 motion references for the SONIC 45K-dual Tracker from the same project. With keyboard control, we retarget the output of NVIDIA GEAR-SONIC’s original G1 Planner to reference poses that match the X2 robot model and its 31-joint policy order. The same X2 Tracker follows both sets of references. The project has demonstrated locomotion on hardware, but the keyboard release candidate still needs closed-loop validation.
- **Whole-body teleoperation** builds on the GR00T-X2 deployment pipeline. Pico sends SMPL body data through XRoboToolkit to the same SONIC 45K-dual Tracker used for locomotion. The Tracker follows the body data directly, providing stable, responsive whole-body motion tracking on the physical robot.

### Key contributions

1. **G1 Planner motion retargeting and zero-shot style transfer** We retarget the output of the original G1 Planner from NVIDIA’s official GEAR-SONIC project in real time to reference poses that match the X2 robot model and its 31-DOF joint order. The X2 Tracker follows those references. By optimizing the retargeting architecture and scheduling, we reduce the latency from Planner output to Tracker input and enable zero-shot transfer of multiple G1 motion styles to X2. This pipeline provides a basis for exposing additional motion-style interfaces in future releases.
2. **Stable reproduction of locomotion and teleoperation on hardware** We ported the SONIC 45K-dual Tracker trained for X2 by the community project `meetsitaram/sonic-x2` to our hardware deployment stack and stably reproduced the `sonic-x2` Locomotion task and the `GR00T-x2` whole-body teleoperation task on the robot. On the robot, the Planner runs inference on the GPU, while critical tasks are scheduled on separate CPU cores to reduce resource contention. Planner and Tracker inference latencies consistently stay below their respective control-cycle budgets, leaving time to receive robot state, pass motion references, and send joint commands. AimDK carries robot state feedback and joint commands, and MuJoCo provides a simulation path for validation.
3. **Joint gain tuning on hardware** Starting from the original Kp and Kd gains provided by `meetsitaram/sonic-x2`, we fine-tune the joint controller for our X2 hardware to improve motion tracking and stability on the physical robot.

## 2. What it does

- **Pico teleoperation** XRoboToolkit receives Pico body poses and controller inputs. Operators can switch between whole-body tracking and joystick locomotion.
- **Keyboard locomotion** Control forward and backward motion, lateral movement, and turning without VR hardware.
- **Local MuJoCo simulation** Both Pico and keyboard work on the operator PC. The Tracker sends joint commands to MuJoCo and receives simulated state feedback over ROS 2, without a robot connection.
- **Real-robot deployment** The Tracker runs on PC2 and receives robot state and sends joint commands via AimDK. AimDK calls the unit that runs the vendor motion controller and hardware interface (MC/HAL) PC1. The scripts configure its address as `SOC0_HOST`.

[![SONIC teleoperation demo for AgiBot X2](docs/assets/demo-cover.png)](docs/assets/demo.mp4)

Click the cover image to play the demo video.

### VR hardware and software

- **Hardware:** Pico 4 is recommended; Pico 4 Ultra is also supported. Use the matching controllers and PICO Motion Trackers. The headset and controllers alone do not provide **Full body** tracking.
- **Headset software:** Download and install `XRoboToolkit-PICO-1.1.1.apk` from the [XRoboToolkit Unity Client v1.1.1 release](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1). If the standard APK is incompatible, use `XRoboToolkit-PICO-1.1.1-SDK29.apk`. The `.unitypackage` is not needed.
- **Operator PC software:** `./app/gear_sonic/install.sh` installs XRoboToolkit PC Service; no separate installation is needed. Connect the headset and the operator PC to the same LAN, then enter the operator PC's IP address (not the robot PC2 address) in **PC Service** on the headset.

See [Connect and calibrate Pico](docs/en/getting-started.md#41-connect-and-calibrate-pico) for installation, connection, and full-body calibration.

## 3. Supported platforms

| Environment | Requirements |
| --- | --- |
| Operator PC | Ubuntu 22.04 x86_64, Python 3.10, and ROS 2 Humble. The simulation window needs a graphical desktop. |
| Robot PC2 | ARM64 Jetson with JetPack 6.2 / L4T R36.4.3. Build inside Podman using the robot's existing ROS 2 Humble installation. |

The hardware demos do not validate the current published instructions. Source builds and end-to-end runs on the operator PC and PC2 still need verification. Keyboard and ROS locomotion are not validated routes.

## 4. Documentation

- Start with desktop simulation. [Getting started](docs/en/getting-started.md)
- For hardware setup after simulation, follow the PC2 deployment steps for Pico or keyboard locomotion. [PC2 deployment](docs/en/getting-started.md#5-pc2-deployment-and-preflight)
- Explore Pico controls and startup options. [Usage examples](docs/en/usage-examples.md)
- [Interfaces](docs/en/interfaces.md) — Configuration, communication, and message interfaces
- [Architecture](docs/en/architecture.md) — Component responsibilities and data flow
- [FAQ](docs/en/faq.md) — Troubleshooting Pico, simulation, and real-robot operation

## 5. Licenses

The Pico project code and documentation use [Mulan PSL v2](LICENSE). The license for original locomotion candidate contributions and the applicable terms for the Pico model weights are not yet confirmed. Public download links do not grant use or redistribution rights; see the [third-party notices](THIRD_PARTY_NOTICES.md).

## 6. Upstream dependencies and bundled assets

### Upstream projects and dependencies

License texts and per-component notes are in the [third-party notices](THIRD_PARTY_NOTICES.md).

| Upstream project | License | Where it is used | How we use it |
| --- | --- | --- | --- |
| [SONIC X2](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/tree/29066c7ca41126ad5299f0515fbb01d9f982bb65) | Applicable terms for these weights unconfirmed | SONIC 45K-dual Tracker | Reuses the upstream 45K-dual Tracker trained for X2 to follow X2 motion references for locomotion or Pico SMPL body data for whole-body teleoperation. Hardware gain tuning starts from the upstream Kp and Kd values. |
| [GEAR-SONIC / GR00T-WholeBodyControl](https://github.com/NVlabs/GR00T-WholeBodyControl) | Apache-2.0 | `app/gear_sonic/` (reference stack for teleoperation and locomotion tasks), `app/gear_sonic_deploy/` (C++ deploy stack) | Reuses the official deployment code and original G1 Planner. For keyboard locomotion, G1 output is retargeted to the X2 model and 31-joint policy order for the shared X2 Tracker, enabling zero-shot transfer of multiple G1 motion styles. |
| [SONIC paper and project page](https://nvlabs.github.io/GEAR-SONIC/) | — | Method reference | Policy structure and observation dimensions follow the method; this repository does not reproduce the training pipeline |
| [IsaacLab](https://github.com/isaac-sim/IsaacLab) | BSD-3-Clause | `app/gear_sonic/isaac_utils/`, observation layout | Keeps the `CircularBuffer` temporal semantics, rotation utilities, and the "temporal-axis reshape" observation layout |
| [TinkerBuggy model page](https://huggingface.co/tinkerbuggy/sonic-x2) | Applicable terms for these weights unconfirmed | KPlanner ONNX weights (revision pinned in `ASSETS.lock.json`) | Provides the KPlanner ONNX weights for Pico joystick locomotion. KPlanner generates X2 motion references for the 45K-dual Tracker. The weights are downloaded and verified against the lockfile and used as provided. |
| [XRoboToolkit SDK](https://github.com/XR-Robotics/XRoboToolkit-PC-Service) | MIT | `app/gear_sonic/scripts/live_pico_smpl_teleop.py`, `xrobotoolkit-sdk` | Receives Pico SMPL body data for whole-body teleoperation and controller input for joystick locomotion. The headset uses the [XRoboToolkit Unity Client](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client). |
| [cnpy](https://github.com/rogersce/cnpy) | MIT | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/cnpy.h` | Vendored verbatim for reading `.npy`/`.npz` observation data |
| [xml.h](https://github.com/mrvladus/xml.h) | MIT | `app/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/xml.h` | Vendored header-only XML parser |
| [Kornia](https://github.com/kornia/kornia) | Apache-2.0 | `app/gear_sonic/trl/utils/kornia_transform.py` | Derived rotation and quaternion conversions; the source notes the origin, and the exact upstream revision and copyright notice are still under review |
| [ONNX Runtime](https://github.com/microsoft/onnxruntime) | MIT | `app/gear_sonic/install.sh`, `tools/install-python.sh`, `assets/pc2/onnxruntime-cpu/` | Runs Planner and Tracker ONNX inference and supports GPU inference for the Planner on hardware. The operator PC downloads x86_64 C++ 1.23.2 at install time; PC2 uses the bundled aarch64 C++ 1.16.3 and the Python 3.10 wheel 1.23.2. |
| [MuJoCo](https://github.com/google-deepmind/mujoco) | Apache-2.0 | `app/gear_sonic_deploy/scripts/x2_mujoco_ros_bridge.py`, `app/gear_sonic/scripts/eval_x2_mujoco.py` | Runs local simulation for locomotion and whole-body teleoperation, with ROS 2 bridging joint commands and simulated state. |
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
| Operator resource archive | `assets/sonic-x2-operator-resources-1.0.2.tar.xz` | 42,127,396 B, sha256 `d8270e37…`; 58 STL meshes and 19 WAV cues | Meshes come from the official X2 URDF package `X2_URDF-v1.3.0.zip` (see [AimDK SDK and URDF sources](https://x2-aimdk.agibot.com/en/latest/get_sdk/index.html); the original direct download could not be verified); see the [local provenance note](app/gear_sonic/data/assets/robot_description/omnihand/README.md) for the OmniHand parts; the cues are generated by the upstream [`gen_pico_audio_cues.py`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/main/gear_sonic/scripts/gen_pico_audio_cues.py) |
| PC2 ONNX Runtime bundles | `assets/pc2/onnxruntime-cpu/` | C++ 1.16.3: 6,251,265 B, sha256 `784dbef9…`; Python 3.10 wheel 1.23.2: 15,219,883 B, sha256 `8f7d1fe0…`; plus `SHA256SUMS` | The C++ package is from the [onnxruntime v1.16.3 release](https://github.com/microsoft/onnxruntime/releases/download/v1.16.3/onnxruntime-linux-aarch64-1.16.3.tgz); the wheel is from [PyPI onnxruntime 1.23.2](https://pypi.org/project/onnxruntime/1.23.2/#files) |
| SONIC 45K-dual policy | `app/policies/x2_sonic_v16ft8_45000_dual.onnx` (downloaded at the pinned revision) | 77,064,707 B, sha256 `572d9fe6…`, md5 `09d7b697…`; 2511-D observation, 31-D action | Downloaded from the upstream GitHub repository at commit `29066c7`; see the [v16ft8 45000 export manifest](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/29066c7ca41126ad5299f0515fbb01d9f982bb65/gear_sonic_deploy/models/x2_sonic_v16ft8_45000.manifest.txt) and section 2 of the [third-party notices](THIRD_PARTY_NOTICES.md) for the weights license |
| KPlanner models for Pico Locomotion | `app/planner_stack/models/planner_onnx/x2_planner_template.onnx` (downloaded at the pinned revision), `x2_planner_primitives.pkl`, `kplanner_idle_anchor_g1teleop_v3_roll0.pkl` | Template graph 735,669,323 B, sha256 `e0c95242…`; primitives 211,692 B and anchor 583 B, verified from the bundle | The template graph comes from `kplanner_onnx/` at revision `f576dd02` on the [TinkerBuggy model page](https://huggingface.co/tinkerbuggy/sonic-x2); primitives and anchor are generated by the upstream [`build_x2_planner_primitives.py`](https://github.com/meetsitaram/GR00T-WholeBodyControl-X2/blob/main/gear_sonic/scripts/build_x2_planner_primitives.py) |

`app/data/idle_stand.x2m2` and `app/gear_sonic/data/human/human_joints_info.pkl` ship with the release as well
and are recorded under the `common-resources` entry in `ASSETS.lock.json`.
