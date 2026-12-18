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
