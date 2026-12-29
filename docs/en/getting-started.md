# Getting started

[简体中文](../cn/getting-started.md)

For your first run, follow **section 1 → section 2 (Pico only) → section 4**. The virtual X2 in MuJoCo should respond to Pico input. You do not need a robot connection or changes to `config/robot.env`.

## Contents

1. [Choose a route and check the environment](#1-choose-a-route-and-check-the-environment)
2. [Install, prepare models, and build](#2-install-prepare-models-and-build)
3. [Keyboard locomotion simulation](#3-keyboard-locomotion-simulation)
4. [Pico teleoperation simulation](#4-pico-teleoperation-simulation)
5. [PC2 deployment and preflight](#5-pc2-deployment-and-preflight)
6. [Pico teleoperation on hardware](#6-pico-teleoperation-on-hardware)
7. [Keyboard locomotion on hardware](#7-keyboard-locomotion-on-hardware)
8. [Models required on PC2](#8-models-required-on-pc2)

## 1. Choose a route and check the environment

Pico desktop simulation requires an Ubuntu 22.04 x86_64 operator PC with a graphical desktop, Python 3.10, ROS 2 Humble, and network access to download dependencies and models. The installer sets up missing ROS 2 Humble dependencies. You also need the repository’s `assets/sonic-x2-operator-resources-1.0.2.tar.xz` (about 40 MiB of simulation meshes and audio cues), about 868 MiB for Git LFS model weights, and space for dependencies, builds, and logs. Desktop simulation uses the CPU and does not require CUDA or the GPU runtime bundle. See [section 4.1](#41-connect-and-calibrate-pico) for the equipment checklist. **Keyboard and ROS locomotion are release candidates; closed-loop operation still needs validation.** PC2 (the computer on the robot) is only needed for hardware deployment. Validate the corresponding desktop simulation before testing on hardware.

| Environment | Pico teleoperation | Keyboard locomotion |
| --- | --- | --- |
| **Simulation** | [§4 Pico simulation](#4-pico-teleoperation-simulation) | [§3 Keyboard simulation](#3-keyboard-locomotion-simulation) |
| **Hardware** (first complete [§5 PC2 deployment](#5-pc2-deployment-and-preflight) once) | [§6 Pico on hardware](#6-pico-teleoperation-on-hardware) | [§7 Keyboard on hardware](#7-keyboard-locomotion-on-hardware) |

## 2. Install, prepare models, and build

### 2.1 First run: install only the Pico route

1. Clone this repository with Git LFS installed. On the operator PC, open the project folder that contains `README.md` and `bin/sonic`. This guide calls it the **SONIC root**.
2. **Operator PC · SONIC root.** Open a terminal there and install the dependencies, Pico receiver, and models. Enter your `sudo` password if prompted for system dependencies:

   Check the [third-party notices](../../THIRD_PARTY_NOTICES.md#2-model-weights) before use. Fetch the required weights with Git LFS before running the installer; the installer does not fetch them again from upstream.

   ```bash
   git lfs pull --include="app/models/planner_sonic.onnx,app/models/x2_sonic_v16ft8_45000_dual.onnx"
   ./app/gear_sonic/install.sh --pico-only
   ```

3. After the installer reports that setup and asset preparation are complete, build and run the startup checks in the same terminal:

   ```bash
   ./tools/build-pc.sh --pico-only
   ```

4. When the command exits successfully, [connect and calibrate Pico](#41-connect-and-calibrate-pico). If a download or verification fails, see [model downloads and verification](faq.md#1-model-download-and-verification).

### 2.2 Candidate features: set up both Pico and keyboard locomotion

Skip this subsection if you only want to try Pico. To prepare both routes, run the default installer and build from the SONIC root on the operator PC. Regenerate `.venv/`, `.deps/`, and `.build/` locally.

```bash
git lfs pull --include="app/models/*.onnx"
./app/gear_sonic/install.sh
```

In China, add `-cn` to use the configured mirrors. The installer sets up ROS 2 Humble, build tools, ONNX Runtime C++, XRoboToolkit PC Service, and MuJoCo. It verifies the LFS model weights and prepares CPU locomotion assets under `app/locomotion/`. Enter your `sudo` password if prompted. Once installation and asset preparation finish, run the build from the same directory.

```bash
./tools/build-pc.sh
```

The default build prepares the native IK library for locomotion, builds the shared AimDK messages and X2 controller once, and runs both Pico and locomotion preflights. Use `--jobs N` to limit build parallelism. Sections 3 and 4 use the same installation and build outputs. Asset preparation checks and extracts `assets/sonic-x2-locomotion-resources-1.0.2.tar.xz` as needed, reuses matching files from the operator archive, and downloads remaining assets from the pinned sources. For offline use, place matching files under `offline-bundle/` as listed in the [locomotion resource lock](../../app/locomotion/resources.lock.json).

To download or verify only the Pico models, run this from the SONIC root:

```bash
./bin/sonic models
```

**Model location:** All three standard ONNX weights are under `app/models/`. Pico and keyboard use different Trackers; Pico joystick and keyboard locomotion share the G1 Planner. The optional keyboard CUDA Graph model is not included.

## 3. Keyboard locomotion simulation

**Operator PC only.** No Pico headset, PC2, or robot configuration is required. Keyboard and ROS locomotion are internal release candidates.

1. Complete [section 2.2](#22-candidate-features-set-up-both-pico-and-keyboard-locomotion), then run this from the SONIC root:

   ```bash
   ./bin/sonic locomotion sim --mode 1
   ```

   `--mode 1` sets the initial gait. This starts the G1 Planner, Tracker, and MuJoCo bridge. Add `--headless` without a graphical desktop or `--plan` to preview startup only.
2. Press `Enter` to prepare the standing pose. Wait for `interpolation done`, then press `Enter` again to enter control. See [keyboard controls](usage-examples.md#2-keyboard-controls-and-modes).
3. Press `Ctrl+C` and wait for the session to exit. On restart, the launcher attempts to clean up orphaned simulation processes owned by your account from this checkout. If the local ZeroMQ pose reference (`17558`), debug data (`17557`), or session command (`17553`) port is still occupied, the launcher reports the listener. Closed-loop operation and shutdown still need validation.

## 4. Pico teleoperation simulation

**Operator PC only.** Keep Pico on the same LAN as the operator PC. Do not start this simulation during a hardware teleoperation session: `service` restarts the current user’s receiver and disconnects the headset, and `pico-sim` replaces the sender session in the same checkout.

### 4.1 Connect and calibrate Pico

#### 4.1.1 Prerequisites

- **Hardware:** We recommend **Pico 4**; **Pico 4 Ultra** is also supported. Get the headset with controllers, plus PICO Motion Trackers for **Full body** tracking; a headset and controllers alone cannot provide full-body tracking. Connect the headset and the operator PC to the same LAN.
- **Operator PC software:** Use the shared setup from section 2. XRoboToolkit PC Service v1.0.0 is installed under `.deps/pc_service/`.
- **Headset software:** Download `XRoboToolkit-PICO-1.1.1.apk` from the [XRoboToolkit Unity Client v1.1.1 release](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1). Use `XRoboToolkit-PICO-1.1.1-SDK29.apk` if the standard APK is incompatible; the `.unitypackage` is not needed. Download and open the APK in the headset’s file manager, or install Android Platform Tools separately on the operator PC (the installer does not provide `adb`). For the USB method, enable developer mode and USB debugging on the headset, connect it over USB, and approve debugging on the headset. On the operator PC, run this from the APK directory (substitute the filename for the SDK29 package):

  ```bash
  adb install -r XRoboToolkit-PICO-1.1.1.apk
  ```

#### 4.1.2 Start the receiver, connect, and calibrate

Check these settings in XRoboToolkit Unity Client on the headset:

| Setting | What to enter or select | How to confirm |
| --- | --- | --- |
| **PC Service** | The operator PC's IPv4 address on the headset's LAN, for example `192.168.1.25`. Use the address you actually find, not the robot's PC2 address. | Find the address and connect in step 2. |
| **Tracking mode** | **Full body**. | Connect the controllers and body trackers, then complete calibration as prompted. |
| **Send Data** | Enable after calibration. | Check the sender and simulation response in section 4.2. |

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

**Operator PC · SONIC root.** After enabling **Send Data**, keep terminal 1 running. `pico-sim` sends data only to the local computer; simulation uses CPU inference. Starting simulation cleans up leftover simulation processes and may stop processes owned by your account that occupy simulation ports. If a port stays occupied, see [simulation troubleshooting](faq.md#2-mujoco-window-and-desktop-simulation).

1. **Terminal 2: start simulation.** Wait for the MuJoCo window before opening terminal 3. The first load may take several dozen seconds.

   ```bash
   ./bin/sonic sim
   ```

2. **Terminal 3: send Pico data to the simulation.**

   ```bash
   ./bin/sonic pico-sim
   ```

3. **Verify whole-body tracking.** Press **A + B + X + Y** together and release. Wait for terminal 3 to show `LOCOMOTION` (joystick walking mode). Leave the joysticks centered, hold the right trigger, and press **B** to switch to whole-body tracking. Once the terminal shows `WHOLE-BODY ENGAGED` and `body OK`, raise your arm slightly and check that the virtual X2 follows. Open `tracker.log` in the `logs/sim_<timestamp>/` directory printed in terminal 2 and look for `CONTROL`. If the window opens but the robot does not follow, see [simulation and Pico troubleshooting](faq.md#2-mujoco-window-and-desktop-simulation).

4. **Exit.** Stop moving and use right trigger + B to leave whole-body tracking. Press `Ctrl+C` in terminal 3 (`pico-sim`), terminal 2 (`sim`), and terminal 1 (`service`), in that order, and wait for each process to exit. See [Pico controls](usage-examples.md#12-teleoperation-controls) for other modes and recording.

## 5. PC2 deployment and preflight

**Hardware only.** Both routes share one copy from the operator PC and one dependency setup and build inside the PC2 container on the robot. For routine startup after deployment, follow section 6 or 7.

> **Hardware takeover safety (Pico and keyboard):** The robot may move unexpectedly, lose balance, or fall when SONIC takes control. Before takeover, suspend it securely with fall protection as required by the manufacturer, clear the hazard zone, and have someone outside the zone ready at the hardware emergency stop. Only if the manufacturer permits, trained personnel may steady the robot by the handle behind its neck from a safe position. Users must assess site-specific risks and assume the risks and consequences of operating the robot, subject to applicable law.

### 5.1 Hardware, firmware, and images

| Item | Requirements |
| --- | --- |
| Robot | AgiBot X2 T2D5 (X2 T2.5) with the matching vendor HAL and MC |
| PC2 | ARM64 Jetson, Ubuntu 22.04, Python 3.10, ROS 2 Humble, JetPack 6.2 / L4T R36.4.3 |
| Podman images | Use the device's existing `localhost/agi/aimdk-dev:dev` base image. The target is `localhost/sonic-x2:pc2`. Contact the device maintainer if the base image is missing. |
| Default GPU backend | The PC2 host needs NVIDIA CDI configured for Podman, read/write access to the GPU device nodes (typically through the `video` group), the CUDA 12.6 development toolkit (`nvcc` and headers), and matching cuDNN 9 runtime libraries. The container script mounts these host components; it does not install them. |
| Network and disk | Pico and the operator PC can communicate, the operator PC can reach PC2, and PC2 can reach the motion-control unit (PC1 in AimDK; `SOC0_HOST` in the scripts). Allow at least 5 GiB on each computer plus space for logs. |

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
| `SOC1_HOST` | Required. Enter the IP address of PC2 on the robot. The operator PC must be able to reach this address. |
| `SOC0_HOST` | The PC1 motion-control unit IP reachable from PC2. Change the prefilled address when it differs on the device. |
| `SOC0_EM_PORT` | PC1 Environment Manager (EM) HTTP port, default `50080`. Match the device configuration. |
| `ROS_DOMAIN_ID` | Read by the keyboard hardware launcher. Default `0`; match the device configuration. |

Both machines need `rsync`. Before running the default sync, prepare both sets of assets using section 2.2. When prompted, enter the robot's PC2 IP address. Use the same address as `SOC1_HOST`.

```bash
./tools/copy-robot.sh
```

The sync script does not read the SSH destination from the configuration. It uses the IP you enter and the fixed SSH account `agi` to write to that account’s `~/sonic-x2/`. By default it verifies and copies both routes’ assets: selected standard models go to `app/models/` and other locomotion assets go to `offline-bundle/`. Both GPU and CPU runtime bundles are synced. For Pico only, pass `--pico-only` to both the sync script and the build in section 5.4; you do not need to prepare the keyboard models first.

### 5.3 Reuse or build the image on the PC2 host

**PC2 host.** The first build uses the base image's APT sources. In China, add `-cn` to `build_image.sh` to use the bundled Tsinghua mirror.

```bash
cd ~/sonic-x2
./app/gear_sonic_deploy/container/build_image.sh &&
./app/gear_sonic_deploy/container/run.sh
```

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

The build verifies the synced model weights under `app/models/`. It reuses verified locomotion assets and verifies and imports missing ones from the `offline-bundle/` synced in section 5.2. The script prepares the native IK library, builds the shared AimDK messages and Tracker once, and runs both Pico and locomotion preflights.

For Pico-only deployments, add `--pico-only` as in section 5.2. The default PC2 build verifies and extracts the bundled ARM64 GPU ONNX Runtime archive (about 512 MiB), reuses a verified extraction, and builds both routes without recompiling ONNX Runtime. `run.sh` supplies NVIDIA CDI devices and mounts the compatible host CUDA 12.6 toolkit and cuDNN 9 runtime. For the optional CPU route, use `SONIC_PC2_BACKEND=cpu` for sync and container creation. An existing GPU container cannot switch backends in place. Desktop simulation remains on CPU.

The GPU preflight runs CUDA inference without starting control. Runtime logs should show `CUDAExecutionProvider` for the Pico Planner, `G1 PLANNER BACKEND: cuda` for the keyboard Planner, and `TRACKER BACKEND: cuda` for the shared Tracker. Without the optional CUDA Graph model, the keyboard Tracker uses standard CUDA.

## 6. Pico teleoperation on hardware


### 6.1 Pico safety notes

- Complete section 5 and follow its hardware takeover safety requirements.
- In an emergency, use the hardware emergency stop first. The software stop gesture is to hold A+X and complete at least three full simultaneous trigger press-and-release cycles within about one second. Continuing to repeat the gesture rapidly escalates to DAMP. In damping, joints remain powered and the robot may slowly sink. The gesture depends on the headset, network, and control path and cannot replace the hardware emergency stop.
- Follow the order below and the vendor's instructions when starting, stopping, or restoring control.

### 6.2 Pico startup and validation

1. **Operator PC and headset.** Install [XRoboToolkit Unity Client v1.1.1](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1) on Pico and put the headset and operator PC on the same LAN. Starting the service restarts any receiver already running under your account, so complete [normal shutdown](#63-normal-pico-shutdown) if a hardware session is active. Then start the receiver from the SONIC root:

   ```bash
   ./bin/sonic service
   ```

   Keep the terminal open. On Pico, set **PC Service** to the **operator PC's LAN IP address**. Set `SOC1_HOST` to the IP address of PC2 on the robot. Connect, select **Full body**, calibrate, and enable **Send Data**.

2. **On the robot · Before startup.** Follow the manufacturer's procedure to free resources used by the native navigation stack and confirm that the previous control session has exited. On the robot's motion-control computer, PC1 (internal address `10.0.1.40`), run `aima em get-app mc` and confirm that MC is `Running`. **Do not stop MC manually.** If it is not running, restore it according to the manufacturer's procedure before continuing. The startup script handles the handoff after the on-site operator confirms it.
3. **Inside the PC2 container on the robot.** After the shared installation, build, and preflight in section 5.4 pass, start the control stack:

   ```bash
   cd /workspace/sonic-x2
   ./bin/sonic stack
   ```

   If an older tracker or watchdog still uses the ports, startup reports the processes and stops. Shut down the old stack normally and confirm MC handoff before retrying. At `Stop MC and launch policy? [y/N]`, the on-site operator checks the configured `SOC0_HOST`, model, joint configuration, and robot readiness before approving the handoff. Enter `n` to cancel. Keep the SSH terminal open.

   Verify that model validation passes, the tracker reports `kind=native_dual_head` and enters `CONTROL`. In Pico Locomotion mode, verify that the G1 Planner publishes references. Check for `FATAL` errors, CUDA load failures, and repeated stale-data warnings before proceeding.
4. **Operator PC · SONIC root.** Keep the receiver running and start the real-robot sender in a separate terminal. Check that the displayed IP address for the robot's PC2 matches `SOC1_HOST`.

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
6. Stop the operator PC's `service` terminal when needed. Have on-site staff restore the native navigation stack according to the vendor procedure.

If handoff times out, keep SSH open, check the MC state on the robot, save the logs, and contact technical support.

### Pico joystick and whole-body tracking

1. Validate in desktop simulation first. Do not use the new path for routine hardware operation before closed-loop acceptance. Update the operator PC and PC2 together. The current Pico entry point echoes Tracker monotonic time to check freshness independently of wall-clock offsets. Keep `x2_debug` feedback reachable and wait for `freshness=robot_feedback` in the sender log. Legacy senders or explicitly disabled feedback still require wall clocks synchronized to within 100 ms.
2. Once `CONTROL` is ready, press A+B+X+Y to enter `LOCOMOTION`. Release the left trigger, then hold it to enable motion: left stick for forward/backward and lateral movement; right stick left/right to turn. Release the left trigger to stop.
3. Once stopped, hold the right trigger and press B to switch between `LOCOMOTION` and `WHOLE_BODY`. See [teleoperation controls](usage-examples.md#12-teleoperation-controls).

## 7. Keyboard locomotion on hardware

Complete desktop closed-loop validation and section 5, including its hardware takeover safety requirements. On-site personnel must verify ownership of joint commands according to the manufacturer's procedures. For the first hardware validation, use the default GPU backend. Add `--plan` to preview startup.

**Keyboard locomotion does not stop or restore MC automatically.**

1. **Before startup · Robot PC1 (internal address `10.0.1.40`).** Confirm the robot is secured with fall protection, the hazard zone is clear, and the hardware emergency stop is ready as described in section 5. Have on-site staff stop the native motion controller (MC), then check its state:

   ```bash
   aima em stop-app mc
   aima em get-app mc
   ```

   Confirm MC has stopped and no other joint-command publisher is active before starting keyboard locomotion.
2. **Inside the PC2 container on the robot.** Use the site’s acceptance procedure after confirming the handoff requirements. Add `--plan` to preview startup. See [keyboard controls](usage-examples.md#2-keyboard-controls-and-modes).

   ```bash
   cd /workspace/sonic-x2
   ./bin/sonic locomotion real --mode 1
   ```

3. **Exit.** Once the session exits fully, have on-site staff restore MC and verify the robot state according to the vendor procedure. Build, inference latency, handoff, and shutdown on the target hardware still need on-site validation.

## 8. Models required on PC2

Pico whole-body teleoperation still follows SMPL directly. Pico joystick and keyboard share the G1 Planner and retargeting; the three standard ONNX files total about 868 MiB. Closed-loop hardware validation is pending.

| Route | Model | Purpose | Size |
| --- | --- | --- | ---: |
| Pico whole-body teleoperation and Locomotion | `x2_sonic_v16ft8_45000_dual.onnx` | SONIC 45K-dual Tracker computes joint targets by tracking either X2 motion references from the Planner or SMPL body data | 73.5 MiB |
| Pico joystick simulation / keyboard | `planner_sonic.onnx` | G1 Planner generates gait references | 738.1 MiB |
| Keyboard locomotion | `x2_sonic_v16ft8_45000_g1.onnx` | Gait Tracker supports CPU and standard CUDA | 55.8 MiB |
| Keyboard locomotion (optional) | `x2_sonic_v16ft8_45000_g1_cuda.onnx` | Tracker model for CUDA Graph | 55.8 MiB |

Supply the optional CUDA Graph model manually. The GPU backend uses standard CUDA when this model is absent. See the [Pico asset lock](../../ASSETS.lock.json) and [locomotion resource lock](../../app/locomotion/resources.lock.json) for model sources, pinned revisions, and SHA-256 checksums.

After preparing the assets on the operator PC in section 2, sync them to PC2 as described in section 5.2. The script syncs both routes by default. Use `--pico-only` or `--locomotion` to sync just the corresponding route.
