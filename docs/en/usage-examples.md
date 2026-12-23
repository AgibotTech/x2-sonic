# Usage examples

[简体中文](../cn/usage-examples.md)

## Contents

1. [Pico input and options](#1-pico-input-and-options)
2. [Keyboard controls and modes](#2-keyboard-controls-and-modes)
3. [ROS Planner example](#3-ros-planner-example)
4. [Launch plans, standalone Planner, and closed-loop simulation](#4-launch-plans-standalone-planner-and-closed-loop-simulation)

## 1. Pico input and options

Run the commands in this section from the SONIC root on the operator PC.

### 1.1 Run without a window or preview startup

First complete the default [Pico desktop simulation](getting-started.md#4-pico-teleoperation-simulation). This section covers only what changes.

| Option | Command | What changes |
| --- | --- | --- |
| `--headless` | `./bin/sonic sim` | Runs the simulation without opening a window. The receiver, Pico sender, and shutdown order stay the same. |
| `--plan` | `./bin/sonic sim` or `./bin/sonic pico-sim` | Prints startup commands without launching processes. This does not validate runtime behavior. |

1. From the SONIC root on the operator PC, replace the terminal 2 command with the first command below for headless operation. To preview startup only, choose one of the last two commands:

   ```bash
   ./bin/sonic sim --headless
   ./bin/sonic sim --plan
   ./bin/sonic pico-sim --plan
   ```

2. In headless mode, open `tracker.log` in the log directory printed at startup and look for `CONTROL`. Check data status in the sender terminal. In plan mode, the command prints the plan and exits.
3. Use the [quick-start shutdown order](getting-started.md#42-start-and-stop-simulation) to stop the terminals. Omit `--headless` next time to restore the window.

### 1.2 Teleoperation controls

The initial mode is `OFF` (teleoperation disabled). `LOCOMOTION` is joystick walking; `WHOLE_BODY` is body tracking. After pressing a button chord, release it and wait for the terminal to report the mode change before the next action.

“Left trigger” and “right trigger” refer to the trigger controls on the Pico controllers.

| Action | Function |
| --- | --- |
| Press A+B+X+Y together | Enter `LOCOMOTION` from `OFF`; press the chord again in an active mode to return to `OFF` |
| In `LOCOMOTION`, hold the left trigger and move the left joystick | Control forward/backward movement and lateral movement |
| In `LOCOMOTION`, hold the left trigger and move the right joystick left or right | Turn |
| Release the left trigger or center the joystick | Stop walking; reset the forward-speed setting to 0.35 m/s |
| Briefly press X / Y in `LOCOMOTION` | Decrease / increase the forward-speed setting by 0.1 m/s per press; range 0.3–0.5 m/s |
| While stopped, hold the right trigger and press B | Switch between `LOCOMOTION` and `WHOLE_BODY`; fresh body-pose data is engaged on entering whole-body mode |
| Hold X alone for at least 0.8 seconds | Start recording full body and controller data; remain still while recording starts |
| Hold Y alone for at least 0.8 seconds | Stop recording and save an NPZ file (NumPy compressed arrays containing full body and controller data); the terminal prints its path |

**Joystick locomotion:** Enter `LOCOMOTION`, hold the left trigger, and move the joystick gently. The default forward-speed setting is 0.35 m/s and the reverse speed is 0.30 m/s; joystick magnitude controls movement intensity. The forward-speed setting resets after each stop.

**Whole-body tracking:** Stop and stand naturally, then press “right trigger + B” to enter `WHOLE_BODY`. With valid body data, the terminal shows `WHOLE-BODY ENGAGED` and should continue to show `body OK` at about 50 Hz. Start with small arm, waist, knee, and ankle movements, then gradually increase the range. To exit, stand steady and press “right trigger + B” to return to `LOCOMOTION`.

Tracking range depends on the robot structure, joint limits, and balance controller. Small steps and short lateral movements may produce a subtle response. Use joystick locomotion when you need direct control of walking and turning.

**Recover after a data interruption:** If body data becomes stale or frozen, stop moving and restore Pico full-body tracking. If the current mode is `WHOLE_BODY`, first press “right trigger + B” to exit, then repeat the chord to re-enter. Confirm `WHOLE-BODY ENGAGED` and `body OK` in the terminal.

In an emergency, use the hardware emergency stop first. See the hardware connection, software stop gesture, and normal shutdown procedures in [PC2 deployment](getting-started.md#6-pico-teleoperation-on-hardware).

## 2. Keyboard controls and modes

Regular SONIC simulation and hardware use these same keyboard controls. Closed-loop behavior still needs validation. Special modes such as mode-jijia and SuperMimic keep their own key mappings.

| Key | Action |
| --- | --- |
| W/S, A/D | Adjust forward/backward or lateral speed by 0.1 m/s per press |
| Q/E | Add/subtract 0.1 rad/s of yaw rate per press, clamped to ±0.9 rad/s; the rate persists after release |
| 1/2/3/Z | Choose slow walk, walk, run, or zombie gait |
| X | Zero movement and yaw rate while keeping the session active |
| Space, Esc, Backspace, Ctrl+C | Request damping and exit the combined simulation |

`--mode 1` selects slow walk. The combined simulation is designed to progress through `DAMPING`, `JOINT_DEFAULT`, and `ACTIVE at zero speed`. Movement keys take effect in ACTIVE.

## 3. ROS Planner example

`./bin/sonic locomotion planner-ros --plan --mode 1` has passed verification and shows the standalone ROS Planner launch plan on the operator PC. The candidate integration uses `gait: 1` on `/sonic/set_gait`, sends velocity on `/sonic/cmd_vel`, and reads `/sonic/reference/pose` downstream. Message compatibility and runtime still need validation. [Candidate ROS interfaces](interfaces.md#2-locomotion-ros-topics-services-and-messages)

## 4. Launch plans, standalone Planner, and closed-loop simulation

Run these verified read-only checks from the SONIC root on the operator PC.

```bash
./bin/sonic locomotion sim --plan --mode 1
./bin/sonic locomotion planner-ros --plan --mode 1
```

Both commands print subprocess launch plans and exit automatically. The combined plan includes the Planner, tracker, and MuJoCo bridge. The standalone Planner plan covers ROS reference publishing and requires a separately integrated downstream consumer. The full SONIC build, closed-loop simulation, and hardware use still need validation.
