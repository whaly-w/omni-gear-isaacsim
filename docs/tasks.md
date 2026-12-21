# Tasks

[Back to README](../README.md)

Choose the task on the GPT-GEAR side with `--task NAME` (default `gptgear_stackbox`), and start the
sim with the matching [scene](simulation.md#scenes).

| Task | Scene | Goal | Queue file (seeds) |
|---|---|---|---|
| `gptgear_stackbox` | `stack` | stack the red box on the blue box | `configs/queues/isaacsim_omnitec_stack.json` (0–19) |
| `gptgear_stackbox_twohand` | `stack` | same, using the other arm as a moving camera | `configs/queues/isaacsim_omnitec_stack_twohand.json` (0–39) |
| `gptgear_stackbox_wristcam` | `stack` | same, but the model sees only the two wrist cameras | `configs/queues/isaacsim_omnitec_stack_wristcam.json` (0–19, 40–49) |
| `gptgear_boxinbox` | `boxinbox` | put the red and green boxes into the tray | `configs/queues/isaacsim_omnitec_boxinbox.json` (0–29) |

Each task can have extra instructions for the model in
`gptgear_isaacsim/prompts/tasks/<task>.md`, appended to the shared prompt. Text inside HTML comments
in those files is not sent to the model.

## Stacking

Tasks `gptgear_stackbox`, `gptgear_stackbox_twohand` and `gptgear_stackbox_wristcam`.

### Layouts

The seed sets the working arm (named in the instruction) and where the boxes are. The layout family
depends on the seed range, the same in every stacking task:

| Seeds | Layout | Working arm |
|---|---|---|
| 0–19, 50 and up | both boxes in front of one arm | that arm |
| 20–29 | both boxes side by side in the middle of the table (8–9 cm apart) | the arm on red's side (which side red is on is random) |
| 30–39 | one box (red or blue) in the middle, the other in front of one arm | the arm on that side, the only one that reaches both |
| 40–49 | **edge:** robot at the table's front edge, both boxes close to the base between the arms | random; it reaches across the centre to both boxes |

| Centre (seed 20, scripted) | Centre and side (seed 30, scripted) |
|---|---|
| ![Seed 20 centre layout](evidence/scripted-centre-seed20.gif) | ![Seed 30 centre and side layout](evidence/scripted-centre-side-seed30.gif) |

- Only the twohand queue includes seeds 20–39, and only the wristcam queue seeds 40–49; the other
  queues stay at 0–19.
- Every seed 20–39 was checked with the robot's kinematics at the 45° grasp pitch: grasp, carrying
  the box 12 cm up and placing it.
- Centre boxes sit at y −0.39 to −0.36. That is closer to the robot than the far box of the front
  layout, because the middle of the table is farther from both shoulders.
- A box in front of an arm closer than y −0.39 cannot be carried over at that height, so the side
  box stays at −0.43 to −0.39.
- In the centre layout both arms reach both boxes, but red must be the near box. The gripper's yaw
  is fixed by the arm's plane, so grasping red on the far side of the centre turns the fingers about
  31° to red's faces, and they push it away instead of gripping it. Placing at that angle is fine.
  Until 2026-12-18 the arm was a coin flip, and seeds 22, 26, 27 and 28 named the far arm.
- `result.json` reports the family as `official_result.box_placement`.

#### Edge layout (seeds 40–49)

- The front ends of the two base rails sit on the table's front edge, so the robot faces out over
  the edge and the rest of the table is behind it. The sim keeps the robot fixed and moves the table
  instead (`robot_table_y` in the layout, `table_world_xy()` in `gptgear_isaacsim/layout.py`). Every
  other seed keeps the robot 20 cm behind the table centre.
- Boxes are drawn from x −0.4…0.4, y −0.27…0 m (base frame; 3 cm inside the edge at y −0.30), at
  least 7 cm apart, kept to what the working arm reaches (`edge_box_ok()`):
  - The arms hang from about 0.35 m up, so neither can work under its own shoulder. Between the
    rails each arm reaches only the far side of the centre line; outside the rails, only a strip
    at y −0.27 to −0.25 on its own side. The rest of the requested range is out of reach.
  - Boxes also stay clear of the rails (|x| 0.145–0.165) and the back crossbar and post (y ≈ 0).
- Reaching across, the arm plane meets a box 30–50° off its faces, and the closing fingers push an
  axis-aligned box away (as in the centre layout). So these seeds turn each box to the working arm's
  gripper yaw at its position (`layout["yaw"]`, `edge_box_yaw()`).
- Checked: kinematics at the 45° grasp pitch on all ten seeds (grasp, lift about 8 cm, hover over
  blue and place), and scripted stacks in the sim on all ten, all `task_success: true`. Before the
  box yaw was added, seeds 41–43 failed (red pushed away).
- The wristcam queue (`configs/queues/isaacsim_omnitec_stack_wristcam.json`) runs them after 0–19.

![Seeds 40–49 from above](evidence/edge-layout-top-40-49.png)

Seeds 40–49 from above, in the sim: the table's front edge is at the top, the robot's back crossbar
at the bottom, the robot's left on the image left. Each box is turned to the working arm's gripper yaw.

### Success

- Red on blue: horizontal offset under 2 cm, and red 4 cm higher (± 1.2 cm).
- Blue still on the table.
- The placing gripper open.

The check runs only after the boxes have settled for 1 s of sim time, so a box that tips off right
after release does not count (`SUCCESS_SETTLE` in `gptgear_isaacsim/native.py`; added 2026-12-18).
Results from before that date counted such tip-offs as successes (see [results.md](results.md)).

### Variants

- **twohand:** the other arm works as a camera. It must never touch the boxes.
- **wristcam:** the model gets no `scene_camera` image, only `left_wrist_camera` and
  `right_wrist_camera`, and its prompt lists only those two.
  - It has to move an arm to look around.
  - `episode.mp4` still records all three cameras; `observations/` holds only what the model saw.
  - Layouts and the success check are the same as `gptgear_stackbox`, so results on seeds 0–19
    compare directly. Its queue also runs the edge layout, seeds 40–49.
  - The prompt tells the model to park the other arm at an **overview pose** first: gripper levelled,
    pulled 7 cm back, 3 cm up and 8 cm toward the middle, in that order. Its camera then looks down
    across the whole box area from behind, like a high scene camera. A true straight-down view is out of
    the arm's reach, and the order matters (other orders hit a shoulder joint limit). Details are in
    `gptgear_isaacsim/prompts/tasks/gptgear_stackbox_wristcam.md`.

    ![Overview views on seeds 0, 20 and 33](evidence/wristcam-overview.png)

    Overview camera on seeds 0 (front layout, left arm as camera), 20 (centre) and 33 (centre and side,
    right arm as camera). Image top is the far side of the table, image right the robot's right.
  - In the edge layout (seeds 40–49) the start views show only the table edge, the floor and a rail.
    The prompt tells the model to check the start views against the expected setup, search when they
    do not match, and get an overall view before acting. For boxes close to the base it gives a
    **side view**: the camera arm closes its gripper, pitches 30° up, then moves 3 cm inward, 10 cm back and 3 cm down,
    then 10 cm further back. It parks next to its own rail, 5 cm above the table, looking across the
    working arm's boxes (they are on its side, since the working arm reaches across the centre).
    - If a box is within 8 cm of the camera gripper there, the camera arm goes back to its start
      pose before the working arm moves; otherwise the grippers collide (seeds 46 and 48 failed
      before this rule).
    - With the gripper open (fingers spread about 9 cm sideways) or moving 5 cm inward, the camera
      arm pushed boxes near its rail by 2–5 cm on the way in (seeds 43, 46). Closed, it moves none.
    - Checked with scripted stacks on all ten seeds, all `task_success: true`, no box moved
      (`gptgear_scripted_episode.py --edge-overview`, a local test script).
    - Models often split or change these moves. Splitting the 10 cm move stops the arm at y −0.15,
      where shoulder_lift is at its limit and the arm stays about 5 mm short (`stalled`). The prompt
      now says a stall is not a reason to end, and `robot_state.<arm>_reach_limit` reports such
      stops. Results: [results.md](results.md#edge-layout-wrist-cameras-only-stalls-2026-12-21).

    ![Side views on seeds 40–49](evidence/wristcam-edge-side-view.png)

    The camera arm's view from the side view on each seed, gripper closed. The boxes are in the upper
    half, with the red base rails as reference lines.
    - A straight-down view of that area is out of reach: the arms hang from above, and each camera
      looks past its fingers, away from its own shoulder. The overview pose above looks away from
      these boxes.

## Box in box

Task `gptgear_boxinbox`.

![Box in box with a far tray, seed 5](evidence/boxinbox-far-seed5.gif)

- Red and green boxes sit in front of the working arm (named in the instruction).
- The tray is 12 × 12 cm, walls 3 cm high, 150 g, and slides on the table.
- **One third of the seeds (`seed % 3 == 2`: 2, 5, 8, …) put the tray far on the other side**, out of
  the working arm's reach. The other arm must first push the tray closer.
  - The model is not told which seeds these are.
  - On the other seeds the tray is within reach, toward the middle or outward.
  - `result.json` reports the tray layout as `official_result.tray_placement`.
- **Success:** checked after 1 s of settling, as for stacking.
  - Both boxes inside the tray and resting on its floor (not on a rim or on each other).
  - Tray upright.
  - Both grippers open.
- The scene camera is wider in this scene so a far tray stays in view.
