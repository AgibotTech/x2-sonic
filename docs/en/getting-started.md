# Getting started

[简体中文](../cn/getting-started.md)

## 1. Choose a route and check the environment

Complete the [shared operator PC setup](#2-install-prepare-models-and-build), then choose a route. **Simulation runs on the operator PC without a robot or `config/robot.env`. PC2 deployment is only for hardware.** Use Ubuntu 22.04 x86_64, Python 3.10, and ROS 2 Humble on the operator PC. Validate the corresponding desktop simulation before testing on hardware. Keyboard and ROS locomotion is an internal release candidate.

| Environment | Pico teleoperation | Keyboard locomotion |
| --- | --- | --- |
| **Simulation** | [§4 Pico simulation](#4-pico-teleoperation-simulation) | [§3 Keyboard simulation](#3-keyboard-locomotion-simulation) |
| **Hardware** (first complete [§5 PC2 deployment](#5-pc2-deployment-and-preflight) once) | [§6 Pico on hardware](#6-pico-teleoperation-on-hardware) | [§7 Keyboard on hardware](#7-keyboard-locomotion-on-hardware) |

## 2. Install, prepare models, and build

**Operator PC · SONIC root. Run the installer and the build once each for both Pico teleoperation and keyboard locomotion.** On a new computer, install and build from the same project directory. Regenerate `.venv/`, `.deps/`, and `.build/` locally.

```bash
./app/gear_sonic/install.sh
```

In China, add `-cn` to use the configured mirrors. The installer sets up ROS 2 Humble, build tools, ONNX Runtime C++, XRoboToolkit PC Service, and MuJoCo. It downloads and verifies the SONIC 45K-dual and KPlanner models for Pico and the CPU locomotion assets under `app/locomotion/`. Enter your `sudo` password if prompted. Once installation and asset preparation finish, run the build from the same directory.

```bash
./tools/build-pc.sh
```

The default build prepares the native IK library for locomotion, builds the shared AimDK messages and X2 controller once, and runs both Pico and locomotion preflights. Use `--jobs N` to limit build parallelism. Sections 3 and 4 use the same installation and build outputs.

To download or verify only the Pico models, run this from the SONIC root:

```bash
./bin/sonic models
```

SONIC 45K-dual comes from GitHub and KPlanner comes from Hugging Face. Pinned revisions and SHA-256 checksums are recorded in the [asset lock](../../ASSETS.lock.json). The locomotion candidate uses separate G1 Planner and G1 Tracker models. Approved public sources and the full AimDK 1.2 build are still pending verification.

**ONNX models are not tracked in Git.** The installer downloads and verifies the SONIC 45K-dual Tracker model for Pico (`x2_sonic_v16ft8_45000_dual.onnx`) and the KPlanner model for Pico Locomotion mode (`x2_planner_template.onnx`) using `ASSETS.lock.json`. Locomotion asset preparation downloads the G1 Planner (`planner_sonic.onnx`) and keyboard Tracker (`x2_sonic_v16ft8_45000_g1.onnx`) using `resources.lock.json`. The optional keyboard CUDA Graph model (`x2_sonic_v16ft8_45000_g1_cuda.onnx`) has no automatic download source; standard CUDA is used when it is absent. Run `./bin/sonic models` to prepare only the two Pico models.

## 3. Keyboard locomotion simulation

After completing section 2, start from the SONIC root on the operator PC. No Pico headset, PC2, or robot configuration is required.

```bash
./bin/sonic locomotion sim --mode 1
```

Launches three processes: KPlanner (generates reference trajectories in Pico Locomotion mode), bridge (connects MuJoCo to the control stack), and tracker (ONNX policy driving the MuJoCo model). `--mode 1` is the initial gait mode. A graphical desktop is required (add `--headless` without `DISPLAY`), and the simulation uses ports `17558 / 17557 / 17553`. After pressing `Ctrl+C`, wait for the session to finish. On restart, the launcher attempts to clean up orphaned simulation processes owned by the current user from this checkout. If a port remains occupied, it reports the listener.

The build reuses verified files and downloads assets with pinned sources into `app/locomotion/`. Asset preparation checks and extracts `assets/sonic-x2-locomotion-resources-1.0.2.tar.xz` as needed, reuses matching files from the operator resource archive, and downloads the remaining assets from the pinned sources. For offline use, place matching files under `offline-bundle/` as listed in the [locomotion resource lock](../../app/locomotion/resources.lock.json).

Add `--plan` to preview the startup plan. Closed-loop operation and shutdown still need validation. See [usage examples](usage-examples.md#2-keyboard-controls-and-modes) for the key bindings.

## 4. Pico teleoperation simulation

### 4.1 Connect and calibrate Pico

#### 4.1.1 Prerequisites

- **Hardware:** We recommend **Pico 4**; **Pico 4 Ultra** is also supported. Get the headset with controllers, plus PICO Motion Trackers for **Full body** tracking; a headset and controllers alone cannot provide full-body tracking. Connect the headset and the operator PC to the same LAN.
- **Operator PC software:** Use the shared setup from section 2. XRoboToolkit PC Service is installed under `.deps/pc_service/`.
- **Install the Pico client:** Install and open [XRoboToolkit Unity Client v1.1.1](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1) on Pico.

  > **Downloading and installing on Pico.** The client APK is only published in GitHub Releases; it is not in the Pico store. The repository is public, so downloading assets requires no GitHub login; sign in or use a proxy only if you hit 403 or rate limiting.
  >
  > **Assets** contains two headset packages; the `.unitypackage` file is for Unity development and is not needed on the headset:
  >
  > | File | Purpose |
  > | --- | --- |
  > | `XRoboToolkit-PICO-1.1.1.apk` | Default package, use this first |
  > | `XRoboToolkit-PICO-1.1.1-SDK29.apk` | Use if the default package fails to launch or reports an incompatible OS version |
  >
  > Install it either way:
  >
  > - **adb (recommended):** enable developer mode on the headset first: Settings → General → About → tap the software version repeatedly until **Developer** appears → turn on USB debugging, then connect over USB. On the operator PC, run this from the directory containing the APK (change the filename if using SDK29):
  >
  >   ```bash
  >   adb install -r XRoboToolkit-PICO-1.1.1.apk
  >   ```
  >
  > - **On the headset:** open the Releases page in the Pico browser, download the APK (saved to `/Download` by default), and tap it in the file manager. Allow unknown sources first: Settings → General → Developer → Install unknown apps, then allow the file manager.

#### 4.1.2 Pico connection and calibration SOP (three steps)

These steps run on the operator PC and headset only. They do not need PC2.

1. **Start the receiver · Operator PC, terminal 1.** Starting the service restarts any receiver already running under your account and disconnects the headset. From the SONIC root, start the receiver and keep the terminal open:

   ```bash
   ./bin/sonic service
   ```

2. **Connect Pico · Operator PC → headset.** Find the operator PC IPv4 address on the Pico LAN:

   ```bash
   ip -br -4 address
   ```

   Open XRoboToolkit Unity Client on Pico, enter the **operator PC IP** in **PC Service**, and connect.

3. **Calibrate and send · Pico.** Select **Full body**, confirm the controllers and body trackers are connected, follow the headset calibration prompts, and enable **Send Data**.

### 4.2 Start and stop simulation

Run from the SONIC root on the operator PC. After enabling **Send Data**, keep the `service` terminal open. Start simulation in a second terminal and wait for the MuJoCo window.

```bash
./bin/sonic sim
```

Start the Pico sender in a third terminal. Enter an active mode as shown in the examples, then confirm `tracker.log` shows `CONTROL` and the simulation responds. [Teleoperation controls and startup options](usage-examples.md#1-pico-input-and-options)

```bash
./bin/sonic pico-sim
```

To exit, stop moving and leave whole-body tracking. Press `Ctrl+C` in the sender, simulation, and receiver terminals in that order and wait for the processes to exit.

## 5. PC2 deployment and preflight

**Hardware only.** Both routes share one copy from the operator PC and one dependency setup and build inside the PC2 container on the robot. For routine startup after deployment, follow section 6 or 7.

### 5.1 Hardware, firmware, and images

| Item | Requirements |
| --- | --- |
| Robot | AgiBot X2 T2D5 (X2 T2.5) with the matching vendor HAL and MC |
| PC2 | ARM64 Jetson, Ubuntu 22.04, Python 3.10, ROS 2 Humble, JetPack 6.2 / L4T R36.4.3 |
| Podman images | Use the device's existing `localhost/agi/aimdk-dev:dev` base image. The target is `localhost/sonic-x2:pc2`. Contact the device maintainer if the base image is missing. |
| Network and disk | Pico and the operator PC can communicate, the operator PC can reach PC2, and PC2 can reach the motion-control board, PC0 (SoC0). Allow at least 5 GiB on each computer plus space for logs. |

> **Prerequisite: deploy the base container from the official AimDK documentation first.**
>
> `localhost/sonic-x2:pc2` is built on top of the AimDK base image `localhost/agi/aimdk-dev:dev`; this repository does not produce the base image. Complete the base image build in the official AimDK documentation before continuing:
>
> - Online documentation (recommended): <https://x2-aimdk.agibot.com> → select the documentation matching your SDK version → **Quick start → Developing in a container**.
> - Local documentation: run `sh ./run_docs.sh` in the SDK root and open `http://127.0.0.1:30101` (on the robot, use a port in 30000–30200), then go to **Quick start → Developing in a container**.
>
> Afterwards, confirm the image exists with `podman images | grep aimdk-dev`. The Ubuntu Ports mirror for the base image is configured in that documentation's `build.sh`; this repository only builds the SONIC image on top of it.

### 5.2 Configure and sync from the operator PC

**Operator PC · SONIC root.** Complete the installation and build in section 2 and validate desktop simulation for your route before configuring the robot. Open `config/robot.env` and keep the `KEY=value` format. Check and resync the configuration when switching robots.

| Setting | Value |
| --- | --- |
| `SOC1_HOST` | Required. The PC2 IP reachable from the operator PC. |
| `SOC0_HOST` | The PC0 motion-control board IP reachable from PC2. Change the prefilled address when it differs on the device. |
| `SOC1_USER` | PC2 SSH username, default `agi` |
| `SOC0_EM_PORT` | PC0 motion controller management port, default `50080`. Match the device configuration. |
| `ROS_DOMAIN_ID` | ROS 2 domain, default `0`. Match the device configuration. |
| `ROBOT_NAME` | Robot name in logs, default `x2` |

Both machines need `rsync`. After preparing both sets of assets on the operator PC, run the default sync command once and enter the PC2 address from `SOC1_HOST` when prompted.

```bash
./tools/copy-robot.sh
```

The script checks both sets of assets against their locks before transfer. The main `rsync` copies deployment files, configuration, and PC2 precompiled GPU runtime and optional CPU dependencies to `~/sonic-x2`, including the locked Pico models in their usual deployment paths, `app/policies/` and `app/planner_stack/models/planner_onnx/`. A separate `rsync` within the same invocation copies the verified locomotion assets (models, meshes, URDFs, scenes, and reference frames) to `~/sonic-x2/offline-bundle/` for verification and import in section 5.4.

### 5.3 Reuse or build the image on the PC2 host

**PC2 host.** The first build uses the base image's APT sources. In China, add `-cn` to `build_image.sh` to use the bundled Tsinghua mirror.

```bash
cd ~/sonic-x2
./app/gear_sonic_deploy/container/build_image.sh &&
./app/gear_sonic_deploy/container/run.sh
```

**Pick mirrors for your region.** `-cn` only hardcodes the Tsinghua mirror; for other regions edit the addresses in the scripts directly:

| File | Location | What to change |
| --- | --- | --- |
| `app/gear_sonic_deploy/container/build_image.sh` | Line 20, `apt_mirror=https://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports` | Replace with a local Ubuntu Ports mirror, e.g. `https://mirrors.aliyun.com/ubuntu-ports`, `https://mirrors.ustc.edu.cn/ubuntu-ports`, or the official `https://ports.ubuntu.com/ubuntu-ports` |
| `app/gear_sonic/install.sh` | `apt_mirror=https://mirrors.tuna.tsinghua.edu.cn/ubuntu` | Ubuntu sources on the operator PC; replace the same way |
| `app/gear_sonic_deploy/container/build.sh` | `pip_index` / `SONIC_HF_MIRROR` / `SONIC_ORT_CN` in the `-cn` branch | PyPI and model download sources inside the container; outside China, omit `-cn` to use the official sources |

When `apt_mirror` is empty the script leaves the base image sources untouched, which works directly on overseas networks. The chosen address participates in the image build fingerprint, so the first build after switching mirrors rebuilds the affected layers.

A matching fingerprint reuses the image. If the base image, `Containerfile`, or mirror option changes, Podman reuses valid layers. The project is mounted at `/workspace/sonic-x2`, so source updates use incremental compilation. The host ROS 2 installation and the existing `$HOME/.aima/env/super_client.xml` are mounted read-only. Set `SONIC_DDS_PROFILE` to select another DDS profile.

For routine access to the existing `sonic-pc2` container, run `run.sh` as shown above.

**When the existing container needs to be recreated.** If `run.sh` reports an image, mount, or backend configuration mismatch, exit the old container shell and confirm that no builds or teleoperation tasks are running. If the container is still running, stop it from the PC2 host.

```bash
podman stop sonic-pc2
```

Once the old container has stopped, run the following on the PC2 host.

```bash
cd ~/sonic-x2
./app/gear_sonic_deploy/container/run.sh --recreate
```

Recreating the container discards its writable layer and preserves the mounted project directory and its build cache.

### 5.4 Prepare models, build, and run preflight in the container

**Inside the PC2 container on the robot · Default GPU backend.** After the single sync in section 5.2, run `build.sh` once to install dependencies, prepare assets, and build for both Pico teleoperation and keyboard locomotion. Sections 6 and 7 use the same build outputs. In China, add `-cn` to use the configured PyPI and Hugging Face mirrors.

```bash
cd /workspace/sonic-x2
./app/gear_sonic_deploy/container/build.sh
```

The build verifies the SONIC 45K-dual and KPlanner models synced to their usual paths. It reuses verified locomotion assets and verifies and imports missing ones from the `offline-bundle/` synced in section 5.2. The script prepares the native IK library, builds the shared AimDK messages and Tracker once, and runs both Pico and locomotion preflights.

The default PC2 build verifies and extracts the bundled ARM64 GPU ONNX Runtime archive (about 512 MiB), reuses a verified extraction, and builds both routes without recompiling ONNX Runtime. `run.sh` supplies NVIDIA CDI devices and mounts the compatible host CUDA 12.6 toolkit and cuDNN 9 runtime. Use `SONIC_PC2_BACKEND=cpu` explicitly for the optional CPU route. Desktop simulation remains on CPU.

The GPU preflight runs CUDA inference without starting control. Runtime logs should show `CUDAExecutionProvider` for the Pico Planner, `G1 PLANNER BACKEND: cuda` for the keyboard Planner, and `TRACKER BACKEND: cuda` for the shared Tracker. Without the optional CUDA Graph model, the keyboard Tracker uses standard CUDA.

## 6. Pico teleoperation on hardware

### 6.1 Pico safety notes

- Before testing on the real robot, set up the lifting harness or support required by the vendor, clear the operating area, and confirm the location and operation of the hardware emergency stop. Keep it within reach.
- In an emergency, use the hardware emergency stop first. The software stop gesture is to hold A+X and complete at least three full simultaneous trigger press-and-release cycles within about one second. Continuing to repeat the gesture rapidly escalates to DAMP. In damping, joints remain powered and the robot may slowly sink. The gesture depends on the headset, network, and control path and cannot replace the hardware emergency stop.
- Follow the order below and the vendor's instructions when starting, stopping, or restoring control.

### 6.2 Pico startup and validation

> **Stop the robot's native navigation stack before starting.** On-device CPU and memory are limited. Running SLAM, perception, and PNC at the same time consumes a large share of both, leaving the control stack short on compute and stretching the inference and tracking periods. Stop these three apps before launching `stack`. Run the following on the robot's PC2 host:
>
> ```bash
> aima em stop pnc
> aima em stop perception
> aima em stop slam
> ```
>
> Use `aima em list` to confirm all three apps have stopped before continuing. When finished, bring them back up following the vendor procedure:
>
> ```bash
> aima em start slam
> aima em start perception
> aima em start pnc
> ```

1. **Operator PC and headset.** Install [XRoboToolkit Unity Client v1.1.1](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1) on Pico and put the headset and operator PC on the same LAN. Starting the service restarts any receiver already running under your account, so complete [normal shutdown](#63-normal-pico-shutdown) if a hardware session is active. Then start the receiver from the SONIC root:

   ```bash
   ./bin/sonic service
   ```

   Keep the terminal open. On Pico, set **PC Service** to the **operator PC's LAN IP**, not the PC2 IP. Connect, select **Full body**, calibrate, and enable **Send Data**.

2. **On the robot · Before startup.** Pico teleoperation requires MC to be running before startup. If MC was stopped for keyboard control, confirm that the keyboard session has exited. From the robot's PC2 host, log in to the motion-control board, PC0 (`10.0.1.40`, configured as `SOC0_HOST`), and run `aima em start mc` on PC0. Follow the manufacturer's procedure to verify **Standing Default** and normal HAL/MC operation.
3. **Inside the PC2 container on the robot.** After the shared installation, build, and preflight in section 5.4 pass, start the control stack:

   ```bash
   cd /workspace/sonic-x2
   ./bin/sonic stack
   ```

   Startup gracefully stops any KPlanner owned by the current user. If an older tracker or watchdog still uses the ports, startup reports the processes and stops. Shut down the old stack normally and confirm MC handoff before retrying. At `Stop MC and launch policy? [y/N]`, the on-site operator checks the PC0 address, model, joint configuration, and robot readiness, then enters `y` to hand off control or `n` to cancel. Keep the SSH terminal open.

   Verify that model validation passes, the tracker reports `kind=native_dual_head` and enters `CONTROL`. In Pico Locomotion mode, verify that KPlanner receives robot state and continues publishing references. Check for `FATAL` errors, CUDA load failures, and repeated stale-data warnings before proceeding.
4. **Operator PC · SONIC root.** Keep the receiver running and start the real-robot sender in a separate terminal. Check that the displayed PC2 address matches `SOC1_HOST`.

   ```bash
   ./bin/sonic pico-robot
   ```

5. **Pico controllers · Enable teleoperation.** The initial mode is `OFF`. Press **A + B + X + Y** together, then release them. Wait for the `pico-robot` terminal to show `LOCOMOTION` before using the [Pico controls](usage-examples.md#12-teleoperation-controls).

### 6.3 Normal Pico shutdown

1. Release the walking trigger, center the joystick, and wait for the robot to stop.
2. If whole-body tracking is active, press right trigger + B to return to `LOCOMOTION`.
3. If recording, hold Y to save and confirm the path printed in the terminal.
4. Press `Ctrl+C` in the operator PC's `pico-robot` terminal and wait for the sender to exit.
5. Press `Ctrl+C` once in the PC2 `stack` terminal. Wait for the program to exit and MC to take over, and confirm the vendor standing state before closing SSH.
6. Stop the operator PC's `service` terminal when needed.

If handoff times out, keep SSH open, check the MC state on the robot, save the logs, and contact technical support.

## 7. Keyboard locomotion on hardware

Complete desktop closed-loop validation and the PC2 build and preflight in section 5.4. On-site personnel must verify robot support, the test area, the emergency stop, and ownership of joint commands according to the manufacturer's procedures. For the first hardware validation, use the default GPU backend. Add `--plan` to preview startup.

**Keyboard locomotion does not stop or start MC automatically.** After securing the robot and confirming that the hardware emergency stop is available, log in from the robot's PC2 host to the motion-control board, PC0 (`10.0.1.40`), and run the following on PC0:

```bash
aima em stop mc
```

Confirm MC has stopped (EM status `Idel`). Then check the four joint command topics **inside the PC2 container on the robot**:

```bash
for t in leg waist arm head; do
  ros2 topic info /aima/hal/joint/$t/command
done
```

Proceed only if all four topics show `Publisher count: 0`. Then run the following from the SONIC root inside the same container:

```bash
./bin/sonic locomotion real --mode 1
```

Follow the terminal prompts after DDS writer authorization and validate stance preparation, control handoff, stopping, and shutdown in that order. After the keyboard control session has fully exited, run `aima em start mc` on PC0 (`10.0.1.40`) to restore MC, then verify the robot state according to the manufacturer's procedure before closing the terminal.

Automatic MC handoff (`stop_app` before launch and `start_app` on exit) belongs to the Pico route `./bin/sonic stack`. Build, inference latency, handoff, and shutdown on the target hardware are pending validation.

## 8. Models required on PC2

In whole-body teleoperation, Pico sends SMPL body data through XRoboToolkit for the SONIC 45K-dual Tracker to follow directly. In Pico Locomotion mode, KPlanner uses `x2_planner_template.onnx` to generate X2 motion references for the same Tracker. The four required ONNX files for both routes total approximately 1.53 GiB.

| Route | Model | Purpose | Size |
| --- | --- | --- | ---: |
| Pico Locomotion | `x2_planner_template.onnx` | KPlanner generates motion references | 701.6 MiB |
| Pico whole-body teleoperation and Locomotion | `x2_sonic_v16ft8_45000_dual.onnx` | SONIC 45K-dual Tracker computes joint targets by tracking either X2 motion references from the Planner or SMPL body data | 73.5 MiB |
| Keyboard locomotion | `planner_sonic.onnx` | G1 Planner generates gait references | 738.1 MiB |
| Keyboard locomotion | `x2_sonic_v16ft8_45000_g1.onnx` | Gait Tracker supports CPU and standard CUDA | 55.8 MiB |
| Keyboard locomotion (optional) | `x2_sonic_v16ft8_45000_g1_cuda.onnx` | Tracker model for CUDA Graph | 55.8 MiB |

Supply the optional CUDA Graph model manually. The GPU backend uses standard CUDA when this model is absent. See the [Pico asset lock](../../ASSETS.lock.json) and [locomotion resource lock](../../app/locomotion/resources.lock.json) for model sources, pinned revisions, and SHA-256 checksums.

After preparing the assets on the operator PC in section 2, sync them to PC2 as described in section 5.2. The script syncs both routes by default. Use `--pico-only` or `--locomotion` to sync just the corresponding route.
