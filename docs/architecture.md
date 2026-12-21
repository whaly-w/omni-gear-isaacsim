# Architecture and reference

[Back to README](../README.md)

## What is what

Five pieces take part in an episode. Only the last two differ between the sim and the real robot.

| Piece | What it is | Where |
|---|---|---|
| **Model** | The AI agent: Codex or Claude Code. It looks at camera images and the robot state, and decides small gripper moves. It only calls four tools (`observe`, `act`, `status`, `finish`); it never sees ROS 2, joint commands or the true object poses. | Started by `scripts/gptgear_codex.sh` or `scripts/gptgear_claude.sh` |
| **GPT-GEAR** | The benchmark framework (a separate repository, `GPT_GEAR_ROOT`). It runs the episode: writes the prompts, starts the model, serves the tools as the `sim` MCP server, checks each observation, and writes the output folder. It knows nothing about this robot. | [GPT-GEAR](https://github.com/6UOOON9/GPT-GEAR), with the small edits listed [below](#changes-inside-gpt-gear) |
| **Adapter** | Our code that plugs this robot into GPT-GEAR. GPT-GEAR passes each tool call to it; the adapter turns `act` into joint targets with IK, publishes them, waits for the arm to settle and captures fresh images. It is the only ROS 2 node on the agent side. GPT-GEAR calls it the *simulator process* or *native* environment, even when it drives the real robot. | `gptgear_isaacsim/` (table below) |
| **Robot** | Either Isaac Sim or the real omnitec-bot. Both take the same joint commands and publish the same joint states and camera images, under the namespace `/omnitec_bot`. | Sim: `scripts/omnitec_stack_env.py`. Real: `omniteclab-deployment` |
| **Judge** | Decides success. In the sim, the sim itself (`task/object_poses`, checked by the adapter). On the real robot, a person: the **operator**, who also places the boxes. | Sim: `layout.py`. Real: `scripts/operator_console.py` |

The adapter's files:

| File | Job |
|---|---|
| `backend.py` | Tells GPT-GEAR how to start the adapter (standard library only, so GPT-GEAR can import it) |
| `simulator.py` | The entry point GPT-GEAR starts; creates `native.IsaacOmnitecNative` |
| `native.py` | The episode logic: reset, one step per `act`, the step limit, image capture, success check, operator queries on the real robot |
| `kinematics.py` | Forward and inverse kinematics from the URDF (numpy only) |
| `ros_client.py` | The ROS 2 node: subscribes to joint states and images, publishes joint commands and the operator query |
| `layout.py` | Shared definitions, also imported by the sim: topic names, cameras, seeds and box layouts, home pose, success checks |

### One step, end to end

1. The model reads the latest camera images and robot state (`observe`).
2. It calls `act` with a small move for one or both grippers: a position change, a rotation change,
   and optionally open or close.
3. GPT-GEAR passes the call to the adapter, which solves IK and publishes one `joint_command`.
4. The robot moves. The adapter watches `joint_states` until the joints settle.
5. The adapter checks success (the sim's object poses, or the operator), captures fresh images and
   returns them to the model through GPT-GEAR.

Each tool call's topics are listed in [ros-interface.md](ros-interface.md#what-happens-on-each-tool-call).

### On the real robot

The agent side is the same; `--real` (or `OMNITEC_TARGET=real`) only changes the reset, the success
check and the wrist camera topics ([hardware.md](hardware.md)). The robot side comes from two launch
files in `omniteclab-deployment` (package `omniteclab_bringup`):

```
Codex / Claude ──MCP──> GPT-GEAR ──> adapter (gptgear_isaacsim, --real)
                                       │   ▲   ▲
             /omnitec_bot/joint_command│   │   │ /omnitec_bot/{left_arm,right_arm}/image_rect + camera_info
                                       ▼   │   │
   omnitec_bot_robot_controller_bringup    │   omnitec_bot_cameras.launch.py
     ros2_control: robot_controller        │     camera_publisher ── <arm>/image_raw + camera_info
       (DeltaChunkController) ──> servos   │     (USB camera, 1280×720 rgb8)         │
     joint_state_broadcaster ──────────────┘                                        ▼
       /omnitec_bot/joint_states               image_proc rectify_node ── <arm>/image_rect

   operator (scripts/operator_console.py) <── task/operator_query ── adapter
                                          ── task/operator_verdict ──>
```

- **Joints:** the controller reads `joint_command` and drives the servos over USB serial;
  `joint_state_broadcaster` publishes `joint_states`. `robot_state_publisher` turns them into TF, which
  only the camera calibration uses.
- **Wrist cameras:** the wide-angle images must be rectified before use, so the adapter reads
  `image_rect` with the camera matrix `p` from `camera_info`. The rectify nodes must run for the whole
  episode ([camera calibration](https://github.com/whaly-w/omniteclab-deployment/blob/main/omniteclab_ros2_ws/docs/camera-calibration.md#fisheye-lenses)).
- **No sim topics:** `task/reset`, `task/scene`, `task/object_poses` and `clock` don't exist. The
  operator places the boxes and answers the success queries instead.

## How the pieces talk

GPT-GEAR never talks to Isaac Sim directly: everything goes over ROS 2 topics.

```
Codex / Claude ──MCP──> GPT-GEAR session ──> gptgear_isaacsim.native (system python + rclpy)
                                                  │  IK on the URDF, joint position targets
                                  ROS 2 (Jazzy)   ▼
   <ns>/joint_command, <ns>/task/reset (seed)  ──────>  Isaac Sim: scripts/omnitec_stack_env.py
   <ns>/joint_states, <ns>/clock               <──────    (PhysX robot + objects, 3 RTX cameras)
   <ns>/{scene_camera,left_arm,right_arm}/image_raw  <──
   <ns>/task/object_poses (scoring only), task/scene, task/reset_done  <──
```

`<ns>` is the sim's ROS namespace, `/omnitec_bot` by default.

The sim only learns the seed (over `task/reset`), never the task name. That is why layout families
are chosen by seed range ([tasks.md](tasks.md#layouts)) and why one sim can serve every task of its
scene.

## ROS 2 topics

All under the sim's namespace. What each MCP tool call sends and waits for is in
[ros-interface.md](ros-interface.md).

| Topic | Type | Direction |
|---|---|---|
| `joint_command` | `sensor_msgs/JointState` (position targets) | to sim |
| `task/reset` | `std_msgs/Int32` (seed) | to sim |
| `joint_states` | `sensor_msgs/JointState` | from sim |
| `clock` | `rosgraph_msgs/Clock` (sim time) | from sim |
| `{scene_camera,left_arm,right_arm}/{image_raw,camera_info}` | `sensor_msgs/Image`, `CameraInfo` | from sim |
| `{scene_camera,left_arm,right_arm}/depth` | `sensor_msgs/Image` 32FC1, metres to the image plane (only with `--depth`) | from sim |
| `task/object_poses` | `geometry_msgs/PoseArray` (scoring only, never shown to the model) | from sim |
| `task/scene` | `std_msgs/String`, latched: `stack` or `boxinbox` | from sim |
| `task/reset_done` | `std_msgs/Int32` (seed of the finished reset) | from sim |
| `task/operator_query`, `task/operator_verdict` | `std_msgs/String`, real robot only ([hardware.md](hardware.md#the-operator-interface)) | to / from operator |

## Robot constraints

- Each arm is a 5-DoF SO-101. At a given gripper position its yaw is fixed by the arm's plane,
  `atan2(x - pivot_x, -(y - pivot_y))`. `robot_state` reports it as `<arm>_arm_plane_yaw_rad`.
- Table-level grasps use a 45° forward-down pitch; straight-down grasps are out of joint range.
- A target the IK misses by more than 0.008 m is refused (`target_outside_workspace`). One it misses
  by 0.002–0.008 m is accepted, but GPT-GEAR's controller then stops the arm with `stalled`, since
  its tolerance is 0.002 m. For those `robot_state` adds `<arm>_reach_limit`:
  `short_of_target_m`, `joints_at_limit` and `rotation_unreachable` (true when the position alone is
  reachable, so the requested rotation is the problem, usually a yaw off the arm's plane). It covers
  that arm's last commanded target and is absent when that target was reachable
  (`gptgear_isaacsim/native.py`, added 2026-12-21).
- Each arm reaches about 0.40 m horizontally from its shoulder pivot at table height.

## Repository layout

| Path | What |
|---|---|
| `scripts/omnitec_stack_env.py` | **Isaac Sim side**: table, robot, scene objects, 3 cameras, ROS 2 I/O |
| `gptgear_isaacsim/` | **GPT-GEAR side**: `native.py` (adapter), `ros_client.py`, `kinematics.py` (IK), `layout.py` (scenes, seeds, success checks), `backend.py`, `simulator.py` |
| `gptgear_isaacsim/prompts/` | prompts for the model: `control.md`, `depth_estimation.md`, `reference.md`, `tasks/<task>.md` |
| `configs/queues/` | queue files, one per task |
| `scripts/gptgear_codex.sh`, `scripts/gptgear_claude.sh` | wrappers for `gpt-gear doctor / run / queue / summarize` |
| `scripts/claude_launcher.py` | swaps `codex exec` for `claude -p` in GPT-GEAR's launcher |
| `scripts/convert_omnitec_bot.py` | URDF → USD (`assets/omnitec_bot/`) |
| `scripts/omnitec_table_scene.py`, `scripts/omnitec_ros2_graph.py`, `scenes/`, `output/` | the first plain table scene, its ROS 2 graph and test images |
| `docs/` | these pages; `docs/evidence/` holds the videos (GIF, MP4 and last frame) |
| `outputs/testing_video/` | scripted test runs (no model) and their scripts: `oracle_stack_test.py`, `gptgear_scripted_episode.py` |

## Changes inside GPT-GEAR

The benchmark is registered with small edits in the GPT-GEAR checkout. They are kept in this
repository as [patches/gpt-gear-isaacsim-omnitec.patch](../patches/gpt-gear-isaacsim-omnitec.patch)
(made against GPT-GEAR `77a538a`). A fresh GPT-GEAR clone does not have them, and every command then
fails with `argument --benchmark: invalid choice: 'isaacsim-omnitec'`. Apply them once per checkout:

```bash
git -C "$GPT_GEAR_ROOT" apply "$PWD/patches/gpt-gear-isaacsim-omnitec.patch"
```

The edits:

- `environments/benchmarks.py` and `environments/tasks.json`: benchmark, defaults, the four task names.
- `environments/__init__.py`, `control/profiles.py`, `execution/session.py`, `execution/cli.py`.
- `execution/prompts.py`: appends `prompts/tasks/<task>.md`.

For `gptgear_stackbox_wristcam` the camera set depends on the task, for this benchmark only:

- `control_profile()` and `observation_profile()` take an optional `task` (`OMNITEC_TASK_CAMERAS` in
  `control/profiles.py`).
- `perception/modalities.py`, `protocol/contracts.py`, `execution/session.py`, `execution/launcher.py` and `execution/prompts.py`
  pass it on.
- The handshake records it as `profile_task` (omnitec only), so GPT-GEAR still rejects any observation
  whose cameras differ from the task's list. Other benchmarks are unchanged.
