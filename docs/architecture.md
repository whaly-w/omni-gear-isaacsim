# Architecture and reference

[Back to README](../README.md)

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

The benchmark is registered with small edits in the GPT-GEAR checkout (see
`git -C ../github_dirs/GPT-GEAR diff`):

- `environments/benchmarks.py`: benchmark, defaults, the four task names.
- `environments/__init__.py`, `control/profiles.py`, `execution/session.py`, `execution/cli.py`.
- `execution/prompts.py`: appends `prompts/tasks/<task>.md`.

For `gptgear_stackbox_wristcam` the camera set depends on the task, for this benchmark only:

- `control_profile()` and `observation_profile()` take an optional `task` (`OMNITEC_TASK_CAMERAS` in
  `control/profiles.py`).
- `protocol/contracts.py`, `execution/session.py`, `execution/launcher.py` and `execution/prompts.py`
  pass it on.
- The handshake records it as `profile_task` (omnitec only), so GPT-GEAR still rejects any observation
  whose cameras differ from the task's list. Other benchmarks are unchanged.
