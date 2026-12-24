# FAQ

[简体中文](../cn/faq.md)

## Contents

1. [Model download and verification](#1-model-download-and-verification)
2. [MuJoCo window and desktop simulation](#2-mujoco-window-and-desktop-simulation)
3. [ROS messages and connections](#3-ros-messages-and-connections)
4. [PC2 image and container mounts](#4-pc2-image-and-container-mounts)

## 1. Model download and verification

If `app/models/` is missing a weight or contains only an LFS pointer, run `git lfs pull` from the SONIC root and rerun preflight.

The locomotion candidate uses separate models. See the [locomotion resource lock](../../app/locomotion/resources.lock.json) for download sources and SHA-256 checksums. The lock does not confirm licensing. Full builds, closed-loop operation, and the license for original locomotion code remain unconfirmed.

## 2. MuJoCo window and desktop simulation

| Symptom | Action |
| --- | --- |
| Pico simulation window does not appear | Run `./bin/sonic sim` from a graphical desktop. Check `echo "$DISPLAY"` and inspect `bridge.log` for OpenGL, GLFW, or model-load errors. |
| The simulation opens but does not respond | Check whether `tracker.log` reaches `CONTROL`. Inspect the planner and bridge logs and verify the Pico teleoperation mode. |
| A Pico simulation port is occupied | `./bin/sonic sim` stops processes owned by the current user that occupy simulation ports. Processes owned by others require their owner or an administrator. |
| Locomotion `--plan` opens no window | Both read-only entry points have passed verification. They print launch plans and exit automatically. Closed-loop simulation still needs validation. See [locomotion examples](usage-examples.md#4-launch-plans-standalone-planner-and-closed-loop-simulation). |

The Pico launcher prints the `logs/sim_<timestamp>/` path. Pico recordings live in `logs/pico_tapes/records/` (manual recordings), `logs/pico_tapes/sessions/` (whole-body tracking), and `logs/pico_tapes/intent_sessions/` (pose inputs).

## 3. ROS messages and connections

| Symptom | Action |
| --- | --- |
| Pico cannot connect | Check the PC Service address and LAN. Run `ss -ltn '( sport = :63901 or sport = :60061 )'` on the operator PC to check the headset connection (`63901`) and local SDK gRPC (`60061`) listeners. |
| The controller is online but `body STALE` appears | Check Full body mode, body trackers, calibration, and Send Data. Restore the data and re-enter whole-body tracking. |
| B does not switch modes | Enter LOCOMOTION, then hold the right trigger and press B. Wait for the terminal to report the mode change. |
| LOCOMOTION is shown but the robot does not walk | Read `[pico_rx]` in `planner.log`: `no_packets` means check the target and port 5563; `waiting_robot_feedback` means check the return path from `x2_debug` port 5557; `release_left_trigger` means release the left trigger after readiness; `wall_clock_future/stale` means the legacy clock protocol is in use, requiring matching endpoint updates or synchronized clocks. Simulation uses ports 5663 and 5657. |
| Locomotion ROS topics or message types are missing | In the candidate integration, check the ROS domain and SDK environment, load a single `aimdk_msgs` build, and check candidate pose QoS. Full AimDK 1.2 compatibility still needs validation. See [candidate interfaces](interfaces.md#2-locomotion-ros-topics-services-and-messages). |

## 4. PC2 image and container mounts

| Symptom | Action |
| --- | --- |
| Image or mount mismatch | Check the project mount from `~/sonic-x2`, the host ROS installation, and DDS settings. Follow the [image reuse instructions](getting-started.md#53-reuse-or-build-the-image-on-the-pc2-host). |
| `CUDA planner requested ... no CUDA EP` | Check the [PC2 GPU prerequisites](getting-started.md#51-hardware-firmware-and-images), ARM64 runtime, and selected backend. Rerun preflight. |
| SSH does not respond | Confirm that the PC2 IP you are connecting to matches `SOC1_HOST` in `config/robot.env`. The sync script uses the fixed `agi` account and ignores `SOC1_USER`. |
| Waiting for MC handoff or shutdown times out | Keep SSH open and check the PC1 address and MC state using [on-site validation and shutdown](getting-started.md#6-pico-teleoperation-on-hardware). For a handoff timeout, collect the logs and contact support. |

On PC2, `logs/<device-name>_<timestamp>/` holds planner and reference-forwarder logs. `app/log/deploy_ritual_<timestamp>/` holds joint control, timing, and robot-state records.

When contacting support, run `./bin/sonic version`, `./bin/sonic verify`, and `ls -lt logs` from the relevant SONIC root. Include the device environment, time of the issue, reproduction steps, and logs. On the operator PC, use `tar -czf sonic-operator-logs.tar.gz logs`. On PC2, use `tar -czf sonic-pc2-logs.tar.gz logs app/log`. If `app/log` has not been created, archive only `logs`.
