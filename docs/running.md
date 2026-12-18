# Running episodes

[Back to README](../README.md)

Start the sim first ([simulation.md](simulation.md)), then run GPT-GEAR from the repository root with
one of the wrappers:

- `scripts/gptgear_codex.sh`: Codex is the model (`doctor`, `smoke`, `run`, `queue`, `summarize`).
- `scripts/gptgear_claude.sh`: Claude Code is the model (`doctor`, `run`, `queue`, `summarize`; no `smoke`).

## One episode

```bash
scripts/gptgear_codex.sh run outputs/boxinbox_5 --task gptgear_boxinbox --seed 5
```

| Option | Meaning |
|---|---|
| `--task NAME` | task to run ([tasks.md](tasks.md)) |
| `--seed N` | layout seed |
| `--max-native-steps N` | robot command steps before the episode is cut off (default 1500) |
| `--namespace NAME` | ROS namespace of the sim to drive |
| `--port N` | GPT-GEAR session port (default 8092) |
| model options | see [models.md](models.md) |

The output folder must not exist yet.

## A queue (success rate over many seeds)

```bash
scripts/gptgear_codex.sh queue outputs/stack_queue --run                               # stacking, seeds 0-19
scripts/gptgear_codex.sh queue outputs/boxinbox_queue --task gptgear_boxinbox --run   # seeds 0-29
scripts/gptgear_codex.sh summarize outputs/stack_queue                                 # success rate
```

- `--task` picks the matching queue file.
- Without `--run`, `queue` only prints the plan.
- To use your own episode list, pass a JSON file first: `queue my_queue.json outputs/my_queue --run`.

## The output folder

| File | What |
|---|---|
| `result.json` | `task_success`, `native_steps`, `valid_for_success_rate`, final object poses |
| `episode.mp4` | the whole episode: scene camera, left wrist camera and right wrist camera side by side |
| `codex_final.txt` | the model's last message |
| `codex_events.jsonl` | every tool call the model made (observe, act, finish) and the token usage |
| `codex_run.json` | model and effort overrides, task, host details |
| `observations/` | the images and robot state the model saw at each step |
| `server.log` | the GPT-GEAR session log (look here for errors) |

Claude runs also write `claude_final.txt` and `claude_usage.json` (models used, cost).

## Success and failure

- An episode **succeeds** as soon as the task's success check holds after a native step. The episode
  ends there.
- It **fails** when the model calls `finish`, the step limit is reached, or the model stops without
  finishing.
- `finish` only ends control; it never claims success.

## Running several simulations

Each sim needs its own `--namespace`, and each GPT-GEAR run its own session `--port` (default 8092).
Give the GPT-GEAR side the same namespace as the sim it should drive:

```bash
# terminals 1 and 2: two sims (they may use different scenes)
$ISAAC_SIM_DIR/python.sh scripts/omnitec_stack_env.py --headless --namespace sim_a
$ISAAC_SIM_DIR/python.sh scripts/omnitec_stack_env.py --headless --namespace sim_b --scene boxinbox

# terminals 3 and 4: one GPT-GEAR run per sim
scripts/gptgear_codex.sh queue outputs/stack_queue    --run --namespace sim_a
scripts/gptgear_codex.sh queue outputs/boxinbox_queue --run --namespace sim_b --port 8093 --task gptgear_boxinbox
```

- The wrapper prints `ROS namespace: /sim_b` at start, and the run records `ros_namespace`.
- `export OMNITEC_ROS_NAMESPACE=sim_a` works instead of `--namespace`.
- Each sim runs slower when sharing the GPU (two headless sims ran at about 0.25× real time each).
  Results are not affected: settling is timed on each sim's own clock.
- Each sim also needs several GB of GPU memory, so check `nvidia-smi` before adding a third.
