# Results

[Back to README](../README.md)

Every run below is in `outputs/`. The videos are copied to `docs/evidence/` as GIF (shown here), MP4
(full quality) and PNG (last frame). Each video shows the scene camera, the left wrist camera and the
right wrist camera side by side. Long episodes play at 2× in the GIFs.

Effort is `medium` everywhere (from `~/.codex/config.toml`) unless said otherwise.

## Model runs

| Task | Model | Seeds | Result | Run folder |
|---|---|---|---|---|
| `gptgear_stackbox_twohand` | `gpt-6.2-sol` | 0–19 | 20/20 recorded, **15/20** after the settle re-check (below) | `queue_stackbox_twohand_sol62_0` |
| `gptgear_boxinbox` | `gpt-6.2-sol` | 5 (far tray) | success, 168 steps | `queue_bib_sol62_0` |
| `gptgear_stackbox_wristcam` | `gpt-6.2-sol` | 0, two runs | 2/2, 133 and 56 steps | `stackbox_wristcam_0_sol62_0`, `_1` |
| `gptgear_stackbox_twohand` | Claude Code, `claude-opus-5-5` | 0, two runs | 2/2, 390 steps ($4.35) and 82 steps ($0.75) | `stackbox_twohand_0_sonnet_1`, `stackbox0_twohand_haiku_1` |
| `gptgear_stackbox_twohand` | `gpt-6-luna` | 0 | failure: `finish` after 41 steps, red beside blue | `stackbox_twohand_0_luna6_1` |
| `gptgear_stackbox_wristcam` | `gpt-6.2-sol` | 0–19, 40–49, before the stall fix | **8/29** valid: 8/20 on 0–19, **0/9** on 40–49; seed 45 a runtime error | `queue_stackbox_wristcam_sol62` |
| `gptgear_stackbox_wristcam` | `gpt-6.3-astra` | 40–49, before the stall fix | 6/6 valid (40–45); 46–49 runtime errors (Codex usage limit) | `queue_stackbox_wristcam_astra63` |
| `gptgear_stackbox_wristcam` | Claude Code, `claude-sonnet-5-5` (medium) | 0–6 (queue stopped during seed 7) | 5/7; seeds 2 and 3 failed, red tipped off blue | `queue_stackbox_wristcam_sonnet55` |
| `gptgear_stackbox_wristcam` | Claude Code, `claude-sonnet-5-5` (medium) | 42 | success, 93 steps | `stackbox_wristcam_40_sonnet55_0` |
| `gptgear_stackbox_wristcam` | `gpt-6.2-sol` | 42 | success, 269 steps | `stackbox_wristcam_42_sol62_0` |
| `gptgear_stackbox_wristcam` | `gpt-6-luna` | 42 | failure: `finish` after 21 steps, halfway through the side view | `stackbox_wristcam_42_luna6_0` |
| `gptgear_stackbox_wristcam` | `gpt-6.2-sol` | 40–49 | **9/10**; seed 45 failed, red fell after release | `queue_stackbox_wristcam_40_49_sol62` |

The Sonnet seed-42 folder is named `_40_` but holds seed 42. The first Sol and Astra wristcam queues
ran before the stall fix below; every later wristcam run has it.

The two Claude folders are named `sonnet` and `haiku`, but `claude_usage.json` lists only
`claude-opus-5-5` for both.

### Twohand stacking, `gpt-6.2-sol`, seed 5

![Twohand stacking, seed 5](evidence/stack-twohand-seed5.gif)

122 steps; red ended 3 mm off blue's centre. [MP4](evidence/stack-twohand-seed5.mp4)

### Box in box with the tray far away, `gpt-6.2-sol`, seed 5

![Box in box, far tray, seed 5](evidence/boxinbox-far-seed5.gif)

The other arm moves the tray into reach first, then the working arm places both boxes.
[MP4](evidence/boxinbox-far-seed5.mp4)

### Wrist cameras only, `gpt-6.2-sol`, seed 0

![Wrist cameras only, seed 0](evidence/wristcam-seed0.gif)

56 steps. The model saw only the two right-hand panels; the scene camera (left panel) is recorded for
the video only. [MP4](evidence/wristcam-seed0.mp4)

### Twohand stacking, Claude Code, seed 0

![Claude twohand stacking, seed 0](evidence/claude-twohand-seed0.gif)

82 steps, checked with the 1 s settle. [MP4](evidence/claude-twohand-seed0.mp4)

### Failure: `gpt-6-luna`, seed 0

![gpt-6-luna failure, seed 0](evidence/luna-twohand-seed0-fail.gif)

The model stopped after 41 steps with red still on the table and called `finish`. See
[troubleshooting.md](troubleshooting.md#the-model-ends-at-once). [MP4](evidence/luna-twohand-seed0-fail.mp4)

### Edge layout, wrist cameras only: stalls (2026-12-21)

The first `gpt-6.2-sol` queue went 0/9 on the edge seeds. On 41, 42, 43, 47 and 49 it called `finish`
right after an act whose feedback said `stalled`, with both boxes already in view.

- **Cause:** GPT-GEAR's controller stops an arm with `stalled` after 5 steps without progress before
  it is within 0.002 m of the target. In those acts the camera arm was 2.7–4.3 mm short: the adapter
  accepts targets up to 0.008 m away (`IK_POSITION_LIMIT`), but the arm cannot get closer. Sol had
  split the side view's 10 cm move into 5 cm steps, and at y −0.15 shoulder_lift is at its limit
  (checked in the sim: 5.3 mm short). With a yaw that does not follow the arm's plane the arm also
  stops about 4 mm short.
- **Fix:** `robot_state.<arm>_reach_limit` now says when the last target is only partly reachable
  ([architecture.md](architecture.md#robot-constraints)), and `prompts/control.md` explains that a
  stall is never by itself a reason to finish. The wristcam and twohand task prompts no longer say
  "stop if feedback shows a stall".
- **After:** `gpt-6.2-sol` went 9/10 on seeds 40–49, with 18 stalled acts across the queue (8 on
  seed 44 alone) and no early finish after one.
- Seed 45 failed differently: red was released about 1 cm off blue's centre and 3 mm above its top,
  then fell and was no longer visible. The video has not been checked yet, so why it fell is open.

### Failure: `gpt-6-luna`, edge seed 42

21 steps. Luna started the side view correctly, then called `finish` after its second act, saying
the overview "pose setup" was not yet achieved, although it had located both boxes. The task prompt
says to get an overall view before the working arm moves and not to call `finish`; Luna treated the
first as a precondition and stopped. Same pattern as
[the model ends at once](troubleshooting.md#the-model-ends-at-once).

### The settle re-check

Runs before 2026-12-18 were scored the moment red touched blue. Some boxes tipped off right after
release and still counted. The success check now waits 1 s of sim time first
([tasks.md](tasks.md#success)).

- In the twohand queue, seeds 3, 12, 14, 16 and 17 tipped off, so the real rate is 15/20.
- Seeds 6 and 7 passed with red 2.2 and 3.0 cm off blue's centre, more than today's 2 cm limit.
  Re-running the queue would settle whether they still count.
- Compare `official_result.object_poses_base` or `current_check_success` in older `result.json`
  files.

The videos stop when success is recorded, so a tip-off after that moment is not in the video.

## Scripted runs (no model)

These check that the robot can reach and do each layout. The arm is driven by a fixed script through
the same GPT-GEAR adapter and ROS topics (`outputs/testing_video/gptgear_scripted_episode.py`). They
say nothing about a model's skill. Details are in
[outputs/testing_video/README.md](../outputs/testing_video/README.md).

| What | Seeds | Result |
|---|---|---|
| Stacking, front layout | 0–7 | 8/8 |
| Stacking, centre and centre-side layouts | 20, 23, 30, 33, 35 | 5/5 |
| Box in box (middle, outward and far trays) | 0, 1, 2, 4, 5 | 5/5 |

| Centre (seed 20) | Centre and side (seed 30) | Far tray drag (seed 2, 2×) |
|---|---|---|
| ![Scripted seed 20](evidence/scripted-centre-seed20.gif) | ![Scripted seed 30](evidence/scripted-centre-side-seed30.gif) | ![Scripted box in box seed 2](evidence/scripted-boxinbox-far-seed2.gif) |
