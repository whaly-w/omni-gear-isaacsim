# Running on the real robot

[Back to README](../README.md)

The GPT-GEAR side can drive the real omnitec-bot instead of Isaac Sim. The robot uses the same ROS 2
topic names as the sim, so the model, prompts, IK and recording are unchanged. Only three things differ:

- **Reset:** both arms go home, and an operator places the boxes where the seed's layout says.
- **Success:** no ground-truth poses exist, so the operator judges success over ROS (see
  [The operator interface](#the-operator-interface)).
- **Cameras:** only the model's cameras must be running. Any other camera is recorded when present and
  shown as a grey panel otherwise.

> **Status (2026-12-20):** tested against a fake robot node only (joint states and wrist cameras,
> no sim topics). It has not run on the real hardware yet.

Supported tasks: the stacking tasks (`gptgear_stackbox`, `gptgear_stackbox_twohand`,
`gptgear_stackbox_wristcam`). **Start with `gptgear_stackbox_wristcam`**: the model sees only the wrist
cameras, so the scene camera's pose doesn't matter yet. `gptgear_boxinbox` is not supported on the real
robot.

## Running an episode

1. Start the robot's drivers (joint states, joint commands, wrist cameras) under the namespace,
   by default `/omnitec_bot`.
2. Start an operator. Either your own node (see [The operator interface](#the-operator-interface)),
   or the terminal console:

   ```bash
   source /opt/ros/jazzy/setup.bash
   python3 scripts/operator_console.py            # add --namespace NAME if not omnitec_bot
   ```

3. Run GPT-GEAR with `--real`, keeping the step limit low for the first runs:

   ```bash
   scripts/gptgear_codex.sh run outputs/real_wristcam_0 --real --task gptgear_stackbox_wristcam --seed 0 --max-native-steps 150
   ```

   `--real` works the same on `scripts/gptgear_claude.sh`, and on `smoke` and `queue`.
   `export OMNITEC_TARGET=real` is the same as `--real`. The wrapper prints
   `target: REAL ROBOT` when it is on.

What happens in each episode:

1. **Home.** Both arms are commanded to the home pose with grippers open (`layout.HOME_ARM`); the
   adapter waits up to 15 s for them to arrive.
2. **Setup query.** The operator is asked to place the boxes at the seed's layout. Box centres are
   given in `base_link` metres, and the query also names the working arm. Answer `ready` to start the
   episode, or `abort`. There is no time limit.
3. **Steps.** The model controls the robot as in the sim. Each step sends one `joint_command`, then
   waits until the joints reach their targets or stop moving, for up to 3 s.
4. **Release query.** After a step that opens the working arm's gripper when it was closed, the adapter
   waits 1 s, then asks whether red is resting on blue.
   - `y` ends the episode as a success, like the sim's success check.
   - `n` lets the episode continue.
5. **Final query.** If the episode ends any other way (the model finishes, or the step limit is hit)
   without a `y`, the operator is asked once more. That answer is the result.
6. **Abort.** `abort` at any time ends the episode as a failure, and the robot gets no further command.
   It still counts as a valid sample for the success rate. `operator_aborted: true` in
   `official_result.json` lets you leave it out.

Queues work too. Each episode starts with its own setup query, so you place the boxes once per seed.

## What the robot side must provide

All topics are under the namespace (`--namespace NAME`, default `/omnitec_bot`).

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `joint_states` | `sensor_msgs/JointState` | robot → agent | The URDF's joint names, e.g. `left_arm_shoulder_pan`, `left_arm_left_finger`. Velocity is optional: if it's empty, it is estimated from successive positions. A driver may split the joints over several messages. |
| `joint_command` | `sensor_msgs/JointState` | agent → robot | Position targets by joint name, about one message per step. The driver must enforce joint position and speed limits; the agent sends single targets with no trajectory or speed limit. |
| `left_arm/image_raw`, `right_arm/image_raw` | `sensor_msgs/Image` | robot → agent | `rgb8`, `bgr8`, `rgba8` or `bgra8`. Square images are best (see below). |
| `left_arm/camera_info`, `right_arm/camera_info` | `sensor_msgs/CameraInfo` | robot → agent | Only `k`, `width` and `height` are used, so `k` must be a real calibration. |
| `scene_camera/image_raw`, `scene_camera/camera_info` | as above | robot → agent | Needed only for `gptgear_stackbox` and `gptgear_stackbox_twohand`; otherwise optional (video only). |
| `task/operator_query`, `task/operator_verdict` | `std_msgs/String` | both | See [The operator interface](#the-operator-interface). |

Not needed on the robot: `task/reset`, `task/reset_done`, `task/scene`, `task/object_poses` and `clock`.
Without `clock`, all waits use wall time.

Images are resized to the model's image size, 512 × 512, and `k` is scaled with them, so a non-square
image (e.g. 640 × 480) still projects correctly. The model does see it stretched, though, so cropping
to square in the driver is better.

## The operator interface

Two `std_msgs/String` topics under the namespace. `scripts/operator_console.py` is a short working
client to copy from.

### `task/operator_query` (agent → operator)

QoS: reliable, depth 1, **transient local** (latched), so a node that starts late still gets the current
query. Subscribe with the same durability. The data is a JSON object:

```json
{
  "id": 1,
  "kind": "setup",
  "question": "seed 0: place the boxes (base_link, box centres, metres): red x=-0.167 y=-0.362; blue x=-0.182 y=-0.430. Working arm: right. Answer 'ready' when placed.",
  "answers": ["abort", "ready", "y", "yes"],
  "details": {"seed": 0, "task": "gptgear_stackbox_wristcam", "arm": "right", "placement": "front",
              "boxes_base_m": {"red": [-0.167, -0.3616, 0.01], "blue": [-0.182, -0.4298, 0.01]}, "step": 0},
  "stamp": 1797755470.73
}
```

| Field | Meaning |
|---|---|
| `id` | Counts up within one episode (one adapter process); a new episode starts again at 1 |
| `kind` | `setup` (place the boxes), `release` (working gripper just opened), `final` (episode over without a `y`) |
| `question` | Text for a person |
| `answers` | Every accepted answer word; anything else is ignored |
| `details` | `step` (steps done so far) always. For `setup` also `seed`, `task`, `arm`, `placement` and `boxes_base_m` (box centres in `base_link`, metres). |
| `stamp` | Wall time the query was sent (Unix seconds) |
| `answered` | Present only on the republished copy once the answer is accepted: `ready`, `yes`, `no` or `abort`. The query is then closed. |

### `task/operator_verdict` (operator → agent)

QoS: reliable, depth 10 (the default). The data is one answer word, case-insensitive:

| Query `kind` | Answers |
|---|---|
| `setup` | `ready` (or `y`, `yes`) to start, `abort` |
| `release` | `y`/`yes` = success, ends the episode; `n`/`no` = continue; `abort` |
| `final` | `y`/`yes` = success, `n`/`no` = failure, `abort` |
| no open query | `abort` stops the episode before the next step moves the robot |

Rules:
- Only answers received **after** a query was sent count, so an old message cannot answer a new query.
- Unknown words are ignored, and the query stays open.
- `release` and `final` time out after 480 s, just inside GPT-GEAR's 600 s request timeout, and the
  episode then ends as a runtime failure. `setup` has no time limit.

From a shell:

```bash
ros2 topic echo /omnitec_bot/task/operator_query
ros2 topic pub --once /omnitec_bot/task/operator_verdict std_msgs/String "{data: y}"
```

### In the results

`official_result.json` gets these fields:
- `target: "real"`;
- `operator`: every query, its answer and the step;
- `operator_aborted`;
- `requested_boxes_base`: where the boxes were meant to be placed.

`host.json` records `target: real`.

## Camera calibration

- **Wrist cameras: trusted from the URDF for now.** The camera's position and direction come
  entirely from the URDF chain down to `<arm>_arm_camera_link` at the measured joint angles. No
  correction is applied for the real hardware. The adapter then multiplies by `WRIST_MOUNT`, a fixed
  180° turn about X. That turn only converts conventions:
  - `camera_link` is ROS-optical style: the lens looks along +Z, image right is +X and image down is +Y.
  - GPT-GEAR's `camera_to_env_gl` is OpenGL style: the lens looks along −Z and image up is +Y.

  The sim uses the same turn for the same reason (Isaac Sim cameras are OpenGL style). The URDF links
  match the real robot, so this should be close. What's left unmodelled is the lens offset inside the
  camera housing, probably a few millimetres. The one assumption is that the real image's right and down
  match `camera_link`'s +X and +Y, which is the image orientation check below.
- **Scene camera: uses the sim's pose for now.** The scene camera is not installed yet. Until it is, the
  adapter assumes the sim's pose: eye at `(0, -0.80, 0.38)` in `base_link`, looking at
  `(0, -0.30, 0)` (`layout.SCENE_CAMERA_EYE` and `SCENE_CAMERA_TARGET`). Install it at exactly that
  pose, or change those two constants. Until then, use `gptgear_stackbox_wristcam`. The video shows a
  grey panel in place of the scene camera.
- **Next step: hand-eye calibration** with `easy_handeye2` and an ArUco marker:
  - eye-in-hand for each wrist camera, giving `camera_link → optical frame` to replace `WRIST_MOUNT`;
  - eye-on-base for the scene camera, giving `base_link → optical frame` to replace the sim pose.

  The results would then be loaded from a calibration file (or TF) instead of the constants above.
  The step-by-step procedure is in the [camera calibration guideline](camera-calibration.md).

## Before the first real run

- **Image orientation (one minute):** at the home pose, the top of each wrist image should be the far
  side of the table, and the right of the image the robot's right, as in the sim. If it's rotated, fix
  it in the driver; otherwise the camera pose GPT-GEAR is given won't match the image.
- **Gripper values:** `layout.GRIPPER_OPEN` (±0.25 rad) and `GRIPPER_CLOSED` (∓0.17 rad) are the sim's
  finger targets. Check that they open and close the real gripper safely, and change them if not.
  `robot_state` derives the gripper opening the model sees from them.
- **Settle time:** each step waits up to 3 s (`$OMNITEC_SETTLE_TIMEOUT`) for the joints to come within
  0.01 rad of their targets. It also returns early once they stop moving.
- **Steady-state correction:** the adapter adds a small per-joint correction, at most 0.06 rad
  (`BIAS_LIMIT`), learned from the gap between commanded and measured joints. That was for gravity
  sag in the sim. Watch it on the real servos; if they creep, set `BIAS_LIMIT = 0`.
- **First runs:** use a low `--max-native-steps` and keep the e-stop in reach.
