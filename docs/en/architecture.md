# Architecture

[简体中文](../cn/architecture.md)

## Contents

1. [Pico and locomotion planners](#1-pico-and-locomotion-planners)
2. [Keyboard, ROS, and G1 Planner](#2-keyboard-ros-and-g1-planner)
3. [Shared tracker, simulation bridge, and PC2 deployment](#3-shared-tracker-simulation-bridge-and-pc2-deployment)

## 1. Pico and locomotion planners

### 1.1 Runtime flow

In whole-body teleoperation, Pico sends SMPL body data through XRoboToolkit for the SONIC 45K-dual Tracker to follow directly. For joystick locomotion in simulation and on hardware, the keyboard G1 Planner (`app/models/planner_sonic.onnx`) and G1-to-X2 retargeting supply references for the Pico Tracker. Closed-loop hardware validation is pending.

```mermaid
flowchart TB
    Pico["Pico: body poses and controller input"] --> Receiver
    subgraph Operator["Operator PC"]
        Receiver["Receiver service / XRoboToolkit SDK"] --> Sender["Intent Sender: calibration and mode"]
        Sender -->|Whole-body teleoperation| LocalSMPL["SMPL body data"] --> Local["Dual-head Tracker: CPU inference"]
        Sender -->|Locomotion| LocalPlanner["Local G1 Planner + G1→X2 retarget"] -->|X2 motion reference| LocalWatchdog["Local Pose Watchdog"] --> Local
        Local -->|ROS 2 joint commands| Sim["MuJoCo ROS Bridge: Domain 77"]
        Sim -->|ROS 2 joint states| Local
    end
    subgraph Robot["Real robot"]
        Planner["PC2: G1 Planner + G1-to-X2 retargeting"] -->|X2 motion reference| Watchdog["PC2: Pose Watchdog"]
        Watchdog -->|Checked motion reference| Tracker["PC2: 45K-dual Tracker"]
        RobotSMPL["SMPL body data"] --> Tracker
        Tracker -->|Tracking commands| PC1["PC1: HAL / MC"]
        PC1 -->|Robot state| Tracker
    end
    Sender -->|Real-robot Locomotion| Planner
    Sender -->|Real-robot whole-body teleoperation| RobotSMPL
```

Arrows show the direction of data. MuJoCo state feedback stays on the operator PC; real-robot state comes from PC1.

After installation, connect Pico to the receiver service and calibrate it. Once body tracking is ready, choose local simulation or real-robot teleoperation. In simulation, MuJoCo supplies robot state, inference runs on the CPU, and ROS uses domain 77.

### 1.2 Source entry points

| Path | Purpose |
| --- | --- |
| `app/gear_sonic/scripts/live_pico_smpl_teleop.py` | Reads and converts Pico body poses through the XRoboToolkit SDK. |
| `app/gear_sonic/scripts/pico_intent_sender.py` | Mode state machine, joystick input, whole-body intent publishing, head/wrist mapping, recording, and logs. |
| `app/gear_sonic/utils/teleop/vr/intent_decoder.py` | Pico controller buttons, triggers, joystick, and mode-switch rules. |
| `app/gear_sonic/scripts/pico_g1_commands.py` | Converts local joystick input to G1 velocity commands and rejects stale messages. |
| `app/gear_sonic/utils/teleop/zmq/zmq_planner_sender.py` | ZMQ pose-message packing and sending helpers. |
| `app/locomotion/scripts/g1_reference_stream.py` | Shared G1 inference, retargeting, and pose publishing. |
| `app/gear_sonic_deploy/scripts/x2_mujoco_ros_bridge.py` | Local MuJoCo simulation and ROS 2 joint-state/command bridge. |

## 2. Keyboard, ROS, and G1 Planner

The internal locomotion candidate takes velocity and gait inputs from the keyboard or ROS. The G1 Planner runs inference, then retargets the output to X2 pose references. Combined simulation passes references to the tracker over local ZMQ. The standalone ROS Planner publishes references for a downstream consumer and leaves tracker startup to the integration. Both read-only launch plans have passed verification. Closed-loop simulation still needs validation. [Locomotion examples](usage-examples.md#4-launch-plans-standalone-planner-and-closed-loop-simulation)

### Keyboard motion control

The default SONIC locomotion keyboard controls take effect in the ACTIVE state:

| Key | Function | Change per press | Velocity limit |
| --- | --- | --- | --- |
| W | Increase forward speed | `vx +0.1 m/s` | Max `+1.0 m/s` |
| S | Decrease forward speed / move backward | `vx -0.1 m/s` | Min `-0.3 m/s` |
| A | Increase leftward speed | `vy +0.1 m/s` | Max `+0.8 m/s` |
| D | Increase rightward speed | `vy -0.1 m/s` | Min `-0.8 m/s` |
| Q | Increase left yaw rate | `yaw_rate +0.1 rad/s` | Max `+0.9 rad/s` |
| E | Increase right yaw rate | `yaw_rate -0.1 rad/s` | Min `-0.9 rad/s` |
| X | Stop and cancel turning | Zero velocities | — |

Each W/S/A/D press adjusts the target velocity cumulatively, and motion continues after the key is released. Each Q/E press adds or subtracts `0.1 rad/s` from `yaw_rate`, clamped to `-0.9–0.9 rad/s`, and the rate persists after release. X zeros movement and yaw rate and cancels turning. The values above are command limits, not measured maximum robot speeds. Regular SONIC simulation and hardware use the shared key handler in `app/locomotion/scripts/operator_session.py`. Existing special-mode mappings, including mode-jijia and SuperMimic, are preserved.

### Runtime logs

Simulation and hardware runs write logs locally on the host where they run. The launcher prints the log directory. `<run>` is a timestamp (Pico routes also include microseconds and PID).

| Entry point | Log directory (relative to SONIC root) | Main contents |
| --- | --- | --- |
| `service` | `logs/service_<run>/` | `output.log`: receiver-service terminal output |
| `pico-sim` / `pico-robot` | `logs/pico-sim_<run>/` / `logs/pico-robot_<run>/` | `output.log`: mode changes, joystick, triggers, body-data status, send rate, and errors |
| `sim` / `stack` | `logs/sim_<run>/` / `logs/<robot-name>_<run>/` | `supervisor.log`, `planner.log`, `watchdog.log`; simulation also has `bridge.log` and `tracker.log`, while hardware has `deploy.log` and `hand_bridge.log` |
| `locomotion sim` / `locomotion real` | `app/locomotion/logs/sim_<run>/` / `app/locomotion/logs/real_<run>/` | `operator.jsonl`: UTC timestamps, keys, target velocities, state changes, recovery, and shutdown; also Planner, Tracker, simulation-bridge or hardware command-guard logs, plus `session_result.json` |
| `locomotion planner-ros` | `app/locomotion/logs/planner_ros_<run>/` | Standalone ROS Planner logs |

Pico receiver, sender, and hardware-deployment terminal output is also saved to disk. Existing recordings under `logs/pico_tapes/` and Tracker data files are retained. Joystick diagnostics are summarized at intervals of at least one second to avoid per-frame output. PC2 logs are available on PC2, while operator-PC logs stay local; log files are not uploaded automatically.

`[planner_tx]` reports send counts and robot-clock feedback status. `[pico_rx]` distinguishes received, decoded, applied, and blocked input. On exit, `planner/planner_timing.json` retains categorized counters under `pico_input`, so a zero-speed reference is not mistaken for proof that no packet arrived. See the [freshness protocol](interfaces.md#14-pico-command-freshness).

## 3. Shared tracker, simulation bridge, and PC2 deployment

Both routes share the C++ tracker and MuJoCo bridge in `app/gear_sonic_deploy/`, with separate models, configurations, and sessions. Locomotion is designed to reuse the PC2 image and mounts. Runtime on the target PC2 still needs validation. [PC2 deployment](getting-started.md#5-pc2-deployment-and-preflight)

### 3.1 Pico runtime on PC2

On the real robot, the PC2 dual-head Tracker sends tracking commands to PC1 HAL/MC in both Pico modes. Retargeted G1 references in Locomotion mode pass through the Pose Watchdog.

After PC2 passes preflight, follow the PC2 deployment guide to check HAL and MC on PC1. During operation, PC1 supplies robot state and PC2 uses that state and the motion reference to compute tracking commands. After shutdown, confirm that MC has taken back control.

### 3.2 Source entry points

| Path | Purpose |
| --- | --- |
| `app/locomotion/scripts/g1_reference_stream.py` | Shared G1 inference, retargeting, and pose publishing. |
| `app/gear_sonic_deploy/scripts/x2_pose_watchdog.py` | Checks planning-reference freshness and applies timeout fallback. |
| `app/gear_sonic_deploy/start_x2_deploy_ritual.sh` | Real-robot startup environment template and entry point called by the unified stack command. |
| `app/gear_sonic_deploy/deploy_x2.sh` | Real-robot deployment, gantry-aware preflight (applies stricter checks when the robot is detected as suspended), and MC handoff. |
| `app/gear_sonic_deploy/scripts/x2_preflight.py` | Checks joint state, IMU, MC status, and command-publisher conflicts. |
| `app/gear_sonic_deploy/src/x2/agi_x2_deploy_onnx_ref/src/` | C++ tracker/deploy inputs, observation construction, safety checks, ONNX inference, and AimDK I/O. |

### 3.3 Reuse the PC2 container

```mermaid
flowchart TB
    Run["Host: run run.sh"] --> Exists{"sonic-pc2 already exists?"}
    Exists -->|No| Create["Create sonic-pc2 from the existing local image"]
    Exists -->|Yes| Match{"Image ID and mount configuration match?"}
    Match -->|Match| Running{"Container running?"}
    Running -->|Yes| Shell["Enter the container Bash"]
    Running -->|Stopped| Start["Start the existing container"] --> Shell
    Match -->|No match| Notice["Report the mismatch; do not stop the old container automatically"]
    Notice --> Stop["Exit the old terminal, confirm no tasks are running, then stop the old container"]
    Stop --> Replace["Explicitly run run.sh --recreate"] --> Create
    Create --> Shell
```

Running `exit` only leaves Bash; run `run.sh` again to re-enter the same container. After updating the image, restarting the old container still uses the old image, so use `--recreate` to replace a **stopped** container. Replacing it discards that container's own file layer but does not delete the host-mounted project. `run.sh` neither builds images nor runs `build.sh`.

### 3.4 Reuse the project build cache

```mermaid
flowchart TB
    Default["build.sh: default download sources"] --> Ready
    CN["build.sh -cn: prefer domestic mirrors"] --> Ready
    Ready{"Reusable ORT artifacts already present?"}
    Ready -->|Yes| Build["Build SONIC and run preflight"]
    Ready -->|Needs ORT preparation| Check{"Required files already cached?"}
    Check -->|Hit| Compile["Reuse .build intermediates and continue building ORT"]
    Check -->|Missing or checksum failed| Download["Download from the selected source, verify SHA-256, then write to cache"]
    Download --> Compile
    Compile --> Install["Install the development library and wheel into .deps/onnxruntime"]
    Install --> Build
```

`.downloads/` holds verified ONNX Runtime source archives, the cuDNN wheel when needed, and the pip cache for ordinary Python dependencies. `.build/` keeps compilation intermediates and `.deps/` keeps installation results. These directories live in the host-mounted project, so exiting, switching containers, or toggling `-cn` never clears them. After a successful build there is no need to exit and re-enter.
