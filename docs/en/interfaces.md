# Interfaces

[简体中文](../cn/interfaces.md)

## Contents

1. [Pico channels and configuration](#1-pico-channels-and-configuration)
2. [Locomotion ROS topics, services, and messages](#2-locomotion-ros-topics-services-and-messages)
3. [Units, frames, QoS, timeouts, and control ownership](#3-units-frames-qos-timeouts-and-control-ownership)

## 1. Pico channels and configuration

### 1.1 Inputs and outputs

Pico sends headset, controller, and body tracking data to the operator PC through XRoboToolkit. TCP `63901` is the headset/device connection port; the local PC Service gRPC endpoint listens on `60061` for SDK reads. Simulation uses local communication and ROS domain `77`.

### 1.2 Connection settings

| Setting | Value |
| --- | --- |
| `ROBOT_NAME` | Device name for log identification, such as `x2` |
| `SOC1_HOST` | Robot PC2 LAN IP; the operator PC must be able to reach it |
| `SOC1_USER` | SSH username on PC2; defaults to `agi` |
| `SOC0_HOST` | IP address of the AimDK motion-control computing unit PC1, set by the device network configuration. Addresses vary; check the route and PC1 address from PC2 instead of assuming a default. |
| `SOC0_EM_PORT` | MC Environment Manager (EM) HTTP port on PC1 (the scripts retain a PC1 compatibility alias); defaults to `50080` unless the device uses a different value |
| `ROS_DOMAIN_ID` | ROS domain used by the robot HAL and MC; use the device's configured value |

### 1.3 Message version

Runtime tooling 1.0.2 aligns with AimDK `dev-v1.2.0` and includes 21 messages and two services. Both endpoints and robot HAL must use matching schemas.

PC2 receives operator intent and exchanges robot state and control data with vendor HAL/MC through ROS 2. `SOC1_HOST` identifies PC2 and `SOC0_HOST` identifies PC1. Here `SOC0` and `SOC1` are script key prefixes, not AimDK PC numbers.

## 2. Locomotion ROS topics, services, and messages

These internal candidate interfaces target ROS 2 Humble and the full AimDK 1.2 SDK. Field and type-support compatibility still need verification.

| Interface | Type | Direction and purpose |
| --- | --- | --- |
| `/sonic/cmd_vel` | `aimdk_msgs/msg/McLocomotionVelocity` | Planner input for forward, lateral, and yaw velocities and their source |
| `/sonic/set_gait` | `aimdk_msgs/srv/SetGait` | Planner accepts a gait ID and returns the result, description, and selected gait |
| `/sonic/reference/pose` | `aimdk_msgs/msg/McSonicPoseRef` | Planner publishes current pose, future references, and software stop state at 50 Hz |

Combined simulation passes references over local ZMQ. ROS references require the standalone Planner and a downstream consumer. Both read-only `--plan` checks have passed. [Locomotion examples](usage-examples.md#4-launch-plans-standalone-planner-and-closed-loop-simulation)

## 3. Units, frames, QoS, timeouts, and control ownership

- Body-frame forward and left are positive in m/s. Counterclockwise yaw is positive in rad/s. Joint poses use the 31-joint MuJoCo order and radians. Root quaternions use XYZW in references and WXYZ in MuJoCo qpos. The default `world` is the Planner's local reference frame.
- Candidate pose QoS is best-effort, keep-last 1, volatile. ROS velocity commands expire to zero after 0.6 s by default. Combined locomotion simulation uses local ROS domain `87`, separate from Pico simulation’s `77`. The standalone Planner uses the caller's ROS domain.
- The active tracker exclusively owns all four HAL joint command topics. Command ownership, timeout protection, and control handoff on the target hardware still need validation.
