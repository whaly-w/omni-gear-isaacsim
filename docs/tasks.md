# Tasks

[Back to README](../README.md)

Choose the task on the GPT-GEAR side with `--task NAME` (default `gptgear_stackbox`), and start the
sim with the matching [scene](simulation.md#scenes).

| Task | Scene | Goal | Queue file (seeds) |
|---|---|---|---|
| `gptgear_stackbox` | `stack` | stack the red box on the blue box | `configs/queues/isaacsim_omnitec_stack.json` (0–19) |
| `gptgear_stackbox_twohand` | `stack` | same, using the other arm as a moving camera | `configs/queues/isaacsim_omnitec_stack_twohand.json` (0–39) |
| `gptgear_stackbox_wristcam` | `stack` | same, but the model sees only the two wrist cameras | `configs/queues/isaacsim_omnitec_stack_wristcam.json` (0–19) |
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
| 0–19, 40 and up | both boxes in front of one arm | that arm |
| 20–29 | both boxes side by side in the middle of the table (8–9 cm apart) | the arm on red's side (which side red is on is random) |
| 30–39 | one box (red or blue) in the middle, the other in front of one arm | the arm on that side, the only one that reaches both |

| Centre (seed 20, scripted) | Centre and side (seed 30, scripted) |
|---|---|
| ![Seed 20 centre layout](evidence/scripted-centre-seed20.gif) | ![Seed 30 centre and side layout](evidence/scripted-centre-side-seed30.gif) |

- Only the twohand queue includes seeds 20–39; the other queues stay at 0–19.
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
  - Layouts, seeds and the success check are the same as `gptgear_stackbox`, so the results compare
    directly.
  - The prompt tells the model to park the other arm at an **overview pose** first: gripper levelled,
    pulled 7 cm back, 3 cm up and 8 cm toward the middle, in that order. Its camera then looks down
    across the whole box area from behind, like a high scene camera. A true straight-down view is out of
    the arm's reach, and the order matters (other orders hit a shoulder joint limit). Details are in
    `gptgear_isaacsim/prompts/tasks/gptgear_stackbox_wristcam.md`.

    ![Overview views on seeds 0, 20 and 33](evidence/wristcam-overview.png)

    Overview camera on seeds 0 (front layout, left arm as camera), 20 (centre) and 33 (centre and side,
    right arm as camera). Image top is the far side of the table, image right the robot's right.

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
