# GPT-Gear-IsaacSim

An Isaac Sim 6.2 environment for the dual-arm **omnitec-bot** on a table, used as a
[GPT-GEAR](https://github.com/6UOOON9/GPT-GEAR) benchmark (`--benchmark isaacsim-omnitec`).

A model (Codex or Claude Code) controls the robot through GPT-GEAR's `sim` tools. GPT-GEAR never
talks to Isaac Sim directly: commands, camera images, joint states and resets all go over ROS 2
topics. The sim supplies the success verdict.

| Stack red on blue, other arm as camera | Box in box, tray far away | Wrist cameras only |
|---|---|---|
| ![Twohand stacking, seed 5](docs/evidence/stack-twohand-seed5.gif) | ![Box in box, far tray, seed 5](docs/evidence/boxinbox-far-seed5.gif) | ![Wrist cameras only, seed 0](docs/evidence/wristcam-seed0.gif) |

All three are `gpt-6.2-sol` successes. Each video shows the scene camera, then the left and right
wrist cameras.

## Results | 18 December 2026

**[Read the results page, with more videos and every run](docs/results.md)**

| Evaluation | Result |
|---|---|
| Twohand stacking, `gpt-6.2-sol`, seeds 0–19 | 15/20 after re-checking for boxes that tipped off (20/20 as first scored) |
| Box in box, far tray, `gpt-6.2-sol` | seed 5 passed |
| Wrist cameras only, `gpt-6.2-sol` | seed 0 passed twice |
| Twohand stacking, Claude Code (`claude-opus-5-5`) | seed 0 passed twice |
| Twohand stacking, `gpt-6-luna` | seed 0 failed: the model gave up |
| Scripted runs (no model) | 18/18 across stacking and box-in-box layouts |

No model results in `outputs/` yet for the plain stacking, wrist-camera and box-in-box queues, or for
twohand seeds 20–39.

## Quick start

Clone with the robot description submodule:

```bash
git clone --recurse-submodules https://github.com/whaly-w/omni-gear-isaacsim.git
```

### Requirements

| What you need | Variable that points to it | Notes |
|---|---|---|
| Isaac Sim 6.2 (standalone install) | `ISAAC_SIM_DIR` | The folder that contains `python.sh`. Only used in the commands you type below. |
| A [GPT-GEAR](https://github.com/6UOOON9/GPT-GEAR) checkout | `GPT_GEAR_ROOT` (optional, see below) | Must have its `codex-mcp` venv built (`.venvs/codex-mcp`, with `gpt-gear` and `mcp` installed), and this repository's patch applied (see [Patch GPT-GEAR](#patch-gpt-gear-once-per-checkout)). |
| ROS 2 (Jazzy) | `ROS_DISTRO` (default `jazzy`) | Installed under `/opt/ros/<distro>`; the wrapper scripts source it themselves. |
| Codex CLI or Claude Code | none | Must be on `PATH` and logged in. |

Set `ISAAC_SIM_DIR` for your machine, for example in your shell profile. `GPT_GEAR_ROOT` is optional:
without it, the wrapper scripts look for GPT-GEAR next to this repository's folder, at `../githubs/GPT-GEAR`
or `../github_dirs/GPT-GEAR` (the two machines' layouts). Set it if your checkout is elsewhere:

```bash
export ISAAC_SIM_DIR=/path/to/isaac-sim-standalone-6.2.0-linux-x86_64
export GPT_GEAR_ROOT=/path/to/GPT-GEAR
```

`TASK` picks the task for the wrapper scripts (default `gptgear_stackbox`; `--task NAME` does the same), and
`OMNITEC_ROS_NAMESPACE` puts a sim's topics under a namespace when running several sims at once.

### Patch GPT-GEAR (once per checkout)

Upstream GPT-GEAR does not know this environment. [patches/gpt-gear-isaacsim-omnitec.patch](patches/gpt-gear-isaacsim-omnitec.patch)
registers it: the `isaacsim-omnitec` benchmark and its four tasks, the `gptgear_isaacsim` package as its code,
the per-task camera set (wrist cameras only for `gptgear_stackbox_wristcam`) and the per-task prompts.
Without it every command fails with `argument --benchmark: invalid choice: 'isaacsim-omnitec'`.

Apply it once to each GPT-GEAR checkout (on every machine, and again after a fresh clone), from this folder:

```bash
git -C "$GPT_GEAR_ROOT" apply --check "$PWD/patches/gpt-gear-isaacsim-omnitec.patch"   # test only, changes nothing
git -C "$GPT_GEAR_ROOT" apply "$PWD/patches/gpt-gear-isaacsim-omnitec.patch"
```

The patch edits files under GPT-GEAR's `src/` without committing; the `codex-mcp` venv is an editable install,
so nothing needs rebuilding. `scripts/gptgear_codex.sh doctor` printing a JSON report (not `invalid choice`)
confirms it.

- **Already applied?** `git -C "$GPT_GEAR_ROOT" apply -R --check "$PWD/patches/gpt-gear-isaacsim-omnitec.patch"`
  succeeds only if it is. Add `-R` without `--check` to undo it.
- **Does not apply** (upstream changed the same code): it was made against GPT-GEAR commit `77a538a`, so either
  `git -C "$GPT_GEAR_ROOT" checkout 77a538a` first, or use `apply --3way` and fix any conflicts by hand, then
  save the new version with `git -C "$GPT_GEAR_ROOT" diff -- src > patches/gpt-gear-isaacsim-omnitec.patch`.
- **Changed GPT-GEAR further?** Save the patch again with the same `git diff` command.

The patch holds no machine paths. Those come from `GPT_GEAR_ROOT` and this folder (the wrapper scripts pass it
as `--env-root`). The queue files hold none either: their `env_root` is `../..`, which GPT-GEAR resolves against
the queue file's folder, so it is always this repository wherever it is checked out. Details: [docs/architecture.md](docs/architecture.md#changes-inside-gpt-gear).

### Running

Run everything from this folder. Terminal 1, the simulation (wait for `[stack_env] ready`):

```bash
$ISAAC_SIM_DIR/python.sh scripts/omnitec_stack_env.py --headless             # stacking tasks
$ISAAC_SIM_DIR/python.sh scripts/omnitec_stack_env.py --headless --scene boxinbox   # box in box
```

Add `--depth` to also publish each camera's depth image on `<camera>/depth` (32FC1, metres). It is off by
default, and GPT-GEAR does not use it. All options are in [docs/simulation.md](docs/simulation.md#options).

Terminal 2, GPT-GEAR:

```bash
scripts/gptgear_codex.sh doctor                                  # checks the setup
scripts/gptgear_codex.sh smoke outputs/isaac_smoke --seed 0      # no model: one hold step through ROS
scripts/gptgear_codex.sh run   outputs/isaac_run_0 --seed 0      # one Codex episode
scripts/gptgear_codex.sh queue outputs/stack_queue --run         # all seeds of a task
```

These use the default task, `gptgear_stackbox`. Add `--task NAME` anywhere after the command to pick
another one from [Tasks](#tasks); `queue` then uses that task's queue config. The sim in Terminal 1 must be
running the matching scene (`--scene boxinbox` for `gptgear_boxinbox`, the default scene for the others).

```bash
scripts/gptgear_codex.sh run   outputs/twohand_run_0 --task gptgear_stackbox_twohand --seed 0
scripts/gptgear_codex.sh run   outputs/wristcam_run_0 --task gptgear_stackbox_wristcam --seed 0
scripts/gptgear_codex.sh queue outputs/boxinbox_queue --task gptgear_boxinbox --run   # needs --scene boxinbox
```

`scripts/gptgear_claude.sh` does the same with Claude Code as the model (no `smoke`), for example:

```bash
scripts/gptgear_claude.sh run outputs/claude_twohand_0 --task gptgear_stackbox_twohand --seed 0
```

## Tasks

| Task | Scene | Goal |
|---|---|---|
| `gptgear_stackbox` | `stack` | stack the red box on the blue box |
| `gptgear_stackbox_twohand` | `stack` | same, using the other arm as a moving camera |
| `gptgear_stackbox_wristcam` | `stack` | same, but the model sees only the two wrist cameras |
| `gptgear_boxinbox` | `boxinbox` | put the red and green boxes into a tray; on a third of the seeds the tray must first be brought into reach |

Layouts, seeds and success checks are in [docs/tasks.md](docs/tasks.md).

## Documentation

| Document | Contents |
|---|---|
| [docs/simulation.md](docs/simulation.md) | Starting Isaac Sim: scenes, options, the ready line |
| [docs/tasks.md](docs/tasks.md) | Each task, the layout families by seed, success checks |
| [docs/running.md](docs/running.md) | Single episodes, queues, the output folder, several sims at once |
| [docs/models.md](docs/models.md) | Choosing the model and reasoning effort, inspecting a run |
| [docs/results.md](docs/results.md) | Every model and scripted run so far, with videos |
| [docs/troubleshooting.md](docs/troubleshooting.md) | Common errors and what they mean |
| [docs/hardware.md](docs/hardware.md) | Running on the real robot (`--real`): what the robot must publish, the operator query/verdict topics, camera calibration status |
| [Camera calibration guideline](https://github.com/whaly-w/omniteclab-deployment/blob/main/omniteclab_ros2_ws/docs/camera-calibration.md) (in omniteclab-deployment) | Camera calibration guideline: lens (`camera_info`) and ArUco hand-eye calibration for the USB cameras, step by step |
| [docs/ros-interface.md](docs/ros-interface.md) | What each MCP tool call does over ROS 2: topics, types, directions |
| [docs/architecture.md](docs/architecture.md) | What is what (model, GPT-GEAR, adapter, robot, operator) and how they connect, in the sim and on the real robot; topics, robot limits, repository layout, GPT-GEAR edits |
