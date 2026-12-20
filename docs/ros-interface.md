# How the model's tool calls become ROS 2 traffic

[Back to README](../README.md)

The model, whether Codex (`scripts/gptgear_codex.sh`) or Claude Code (`scripts/gptgear_claude.sh`),
never connects to ROS 2. It only calls the tools of GPT-GEAR's `sim` MCP server. Each tool call is
forwarded to the simulator process that GPT-GEAR started. That process is
`gptgear_isaacsim.simulator`, which runs on system Python with rclpy. It is the only ROS 2 node on the
agent side, and it exchanges topics with Isaac Sim.

```
Codex / Claude Code
   │  MCP tools: observe, act, status, finish  (+ read_depth / reference tool when enabled)
   ▼
GPT-GEAR MCP server "sim"            protocol/mcp_server.py, stdio, attached via <output>/session.json
   ▼
simulator process                    gptgear_isaacsim.simulator → native.IsaacOmnitecNative
   │                                 → ros_client.RosEnvClient (rclpy, background spin thread)
   │  ROS 2 topics under <ns>
   ▼
Isaac Sim                            scripts/omnitec_stack_env.py
```

The two wrappers differ only in which agent process connects to the MCP server:

- **Codex:** `gpt-gear` starts `codex exec`, and Codex is limited to the `mcp__sim` tools.
- **Claude:** `scripts/claude_launcher.py` starts `claude -p` instead. It writes `claude_mcp.json`
  pointing at the same MCP server and allows only the `mcp__sim__*` tools. Built-in tools are off
  unless you pass `--claude-builtin-tools`.

The ROS 2 side is identical for both.

## Namespace

Every topic sits under one namespace, `<ns>`, so several sims can run side by side. The default is
`/omnitec_bot`. Pick another with `--namespace NAME` on both the sim and the wrapper, or export
`OMNITEC_ROS_NAMESPACE=NAME`. The topic names come from `topics()` in
[gptgear_isaacsim/layout.py](../gptgear_isaacsim/layout.py).

## Topics

| Topic | Type | Direction | Used for |
|---|---|---|---|
| `<ns>/joint_command` | `sensor_msgs/JointState` | agent → sim | Joint position targets for one step (names + positions, no velocities) |
| `<ns>/task/reset` | `std_msgs/Int32` | agent → sim | Reset to the layout for this seed |
| `<ns>/joint_states` | `sensor_msgs/JointState` | sim → agent | Measured joint positions and velocities |
| `<ns>/clock` | `rosgraph_msgs/Clock` | sim → agent | Sim time, so settle timeouts are in simulation seconds |
| `<ns>/task/reset_done` | `std_msgs/Int32` | sim → agent | Seed of the reset that just finished |
| `<ns>/task/scene` | `std_msgs/String`, latched (TRANSIENT_LOCAL) | sim → agent | Scene the sim built: `stack` or `boxinbox` |
| `<ns>/task/object_poses` | `geometry_msgs/PoseArray` | sim → agent | True object poses in the base frame, used **only for scoring** |
| `<ns>/scene_camera/image_raw` | `sensor_msgs/Image` | sim → agent | Fixed scene camera (rgb8 / rgba8 / bgr8) |
| `<ns>/scene_camera/camera_info` | `sensor_msgs/CameraInfo` | sim → agent | Camera matrix K and image size |
| `<ns>/left_arm/image_raw` | `sensor_msgs/Image` | sim → agent | Left wrist camera |
| `<ns>/left_arm/camera_info` | `sensor_msgs/CameraInfo` | sim → agent | |
| `<ns>/right_arm/image_raw` | `sensor_msgs/Image` | sim → agent | Right wrist camera |
| `<ns>/right_arm/camera_info` | `sensor_msgs/CameraInfo` | sim → agent | |
| `<ns>/{scene_camera,left_arm,right_arm}/depth` | `sensor_msgs/Image` 32FC1, metres | sim → agent | Published only with `--depth`; the agent side does not subscribe |

Images and `camera_info` use sensor-data QoS, as does `clock`. `task/scene` is latched, so a
client that starts after the sim still receives it. Everything else uses depth 10.

On the real robot (`--real`) the same names are used, but `task/reset`, `task/reset_done`,
`task/scene`, `task/object_poses` and `clock` are not needed. Instead, the episode setup and success use
`task/operator_query` and `task/operator_verdict`; see [hardware.md](hardware.md).

## What happens on each tool call

All of this is in [gptgear_isaacsim/native.py](../gptgear_isaacsim/native.py) and
[gptgear_isaacsim/ros_client.py](../gptgear_isaacsim/ros_client.py).

### Episode start (before the model gets control)

1. Wait up to 60 s until `joint_states`, `task/object_poses`, `task/scene`, and the image and
   `camera_info` of all three cameras have each arrived at least once.
2. Check that `task/scene` matches the task. For example, `gptgear_boxinbox` needs a sim started
   with `--scene boxinbox`.
3. Publish the seed on `task/reset`. Wait until the same seed comes back on `task/reset_done`,
   resending every 10 s in case a message was lost.
4. Read `task/object_poses` to confirm the task is not already solved, then capture the first
   images.

### `act`

The model sends one or two `delta_pose` commands. Each one gives an arm, a position change `dpos`, a
rotation change `dquat` and an optional gripper `open`/`close`. For each command:

1. Inverse kinematics on the URDF turns the target pose into arm joint targets, on the agent side.
   If the IK residual is more than 8 mm, the target is outside the workspace and that arm holds its
   position.
2. **One `joint_command` message** carries the new arm targets plus the finger targets of both arms.
3. Read `joint_states` and `clock` until the joints settle, for at most 1.5 s of sim time.
4. Read `task/object_poses` to check success. If the task looks done, wait 1 s more of sim time and
   check again, so a box that tips over after release does not count.
5. Capture fresh images from every camera's `image_raw` that arrived after the command.

### `observe`

`observe` sends nothing over ROS 2. It returns the images captured after the last step and the robot
state from `joint_states`. The end-effector poses in that state come from forward kinematics.

### `status`, `finish`

No ROS 2 traffic.

## What the model sees

- **Never `task/object_poses`.** It is used only for the success check and `result.json`.
- **Only the cameras of its task.** All three cameras are always subscribed and recorded in the
  episode video. The model, though, only gets the cameras in the task's control profile. For
  example, `gptgear_stackbox_wristcam` shows only the two wrist cameras.

## Checking it live

With a sim running:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list | grep omnitec_bot
ros2 topic echo /omnitec_bot/joint_command          # one message per act
ros2 topic echo /omnitec_bot/task/reset_done
ros2 topic hz   /omnitec_bot/scene_camera/image_raw
```
