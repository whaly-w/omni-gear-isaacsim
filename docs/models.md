# Model and reasoning effort

[Back to README](../README.md)

## Options

| | Codex (`gptgear_codex.sh`) | Claude (`gptgear_claude.sh`) |
|---|---|---|
| Model | `--codex-model NAME` | `--claude-model NAME` (e.g. `claude-opus-5-5`, `claude-sonnet-5-5`, or `opus`, `sonnet`) |
| Effort | `--codex-reasoning-effort LEVEL` (`low`, `medium`, `high`, `xhigh`) | `--claude-effort {low,medium,high,xhigh,max}` |
| In a queue file | `"codex_model"`, `"codex_reasoning_effort"` | not read: pass the flags to `queue` |
| Fallback | `~/.codex/config.toml` | Claude Code's own default model |

```bash
scripts/gptgear_codex.sh  run outputs/run_a --seed 0 --codex-model gpt-6.1-sol --codex-reasoning-effort high
scripts/gptgear_claude.sh run outputs/run_b --seed 0 --claude-model sonnet --claude-effort high
```

## Which value wins

For Codex, the first one set wins: **the flag, then the queue file (queues only), then
`~/.codex/config.toml`**. Right now:

- `~/.codex/config.toml`: `model = "gpt-6-luna"`, `model_reasoning_effort = "medium"`. This applies to
  any `run` without flags.
- All queue files: `"codex_model": "gpt-6.1-sol"`, no effort (so `medium` from the config).

So a `run` and a `queue` without flags use different models. To compare models, always pass the
model and effort explicitly. `codex_run.json` records only what was passed: `null` there means the
value came from the config, not that none was used.

For Claude, check `claude_usage.json` (`modelUsage`) for the model that actually answered.

## Inspecting a run

To see what a Codex run actually did (overrides, tool calls, reasoning tokens, result):

```bash
python3 - outputs/run_a <<'PY'
import json, sys
from pathlib import Path
run = Path(sys.argv[1]); cr = json.load(open(run / 'codex_run.json'))
print('model override:', cr['model_override'], '| effort override:', cr['reasoning_effort_override'])
tools, usage = [], None
for line in open(run / 'codex_events.jsonl'):
    e = json.loads(line)
    if e.get('type') == 'item.completed' and e['item'].get('type') == 'mcp_tool_call':
        tools.append(e['item']['tool'])
    if e.get('type') == 'turn.completed':
        usage = e['usage']
print('tool calls:', len(tools), tools[:15])
print('reasoning tokens:', usage and usage.get('reasoning_output_tokens'))
r = json.load(open(run / 'result.json')); print('success:', r['task_success'], '| native steps:', r['native_steps'])
PY
```

A run that used very few reasoning tokens and called `finish` early is the model giving up, not a
setup fault: see [troubleshooting.md](troubleshooting.md#the-model-ends-at-once).
