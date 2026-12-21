#!/usr/bin/env bash
# Run GPT-GEAR against the Isaac Sim omnitec-bot environment with Claude Code as the policy
# (same as scripts/gptgear_codex.sh, which uses Codex).
#
# 1) In one terminal, start Isaac Sim (GUI or --headless):
#      $ISAAC_SIM_DIR/python.sh scripts/omnitec_stack_env.py
# 2) In another terminal:
#      scripts/gptgear_claude.sh doctor
#      scripts/gptgear_claude.sh run    outputs/claude_run_0   [--seed 0] [--claude-model M] [--claude-effort E]
#      scripts/gptgear_claude.sh queue  outputs/claude_queue   [--run]    [--claude-model M] [--claude-effort E]
#      scripts/gptgear_claude.sh summarize outputs/claude_queue
#
# Task: --task gptgear_stackbox (default, one arm) or --task gptgear_stackbox_twohand
# (other arm used as a moving camera), --task gptgear_stackbox_wristcam (model sees only the two
# wrist cameras), or --task gptgear_boxinbox (red + green boxes into a tray;
# needs Isaac Sim started with --scene boxinbox). queue picks the matching configs/queues file.
# Several sims: --namespace NAME (or export OMNITEC_ROS_NAMESPACE=NAME).
# Claude options: --claude-model, --claude-effort {low,medium,high,xhigh,max}, --claude-bin PATH,
#                 --claude-builtin-tools "Read,Bash" (default none), --claude-bare
# Real robot instead of Isaac Sim: --real (or export OMNITEC_TARGET=real); see docs/hardware.md.
# Environment overrides: GPT_GEAR_ROOT, ROS_DISTRO, SIM_PYTHON, MCP_PYTHON, OMNITEC_TARGET.
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# GPT-GEAR checkout: $GPT_GEAR_ROOT if set, otherwise the first that exists of the layouts in use,
# both next to this repository's parent folder (e.g. omnitec_ws/githubs/GPT-GEAR, omnitech_ws/github_dirs/GPT-GEAR).
if [[ -z "${GPT_GEAR_ROOT:-}" ]]; then
  for candidate in "$WS/../githubs/GPT-GEAR" "$WS/../github_dirs/GPT-GEAR"; do
    if [[ -d "$candidate/src/environments" ]]; then GPT_GEAR_ROOT="$(cd "$candidate" && pwd)"; break; fi
  done
fi
GPT_GEAR_ROOT="${GPT_GEAR_ROOT:-}"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
SIM_PYTHON="${SIM_PYTHON:-/usr/bin/python3}"   # system python: has rclpy, numpy, scipy, PIL
MCP_PYTHON="${MCP_PYTHON:-$GPT_GEAR_ROOT/.venvs/codex-mcp/bin/python}"   # has gpt-gear + mcp==1.29.1
TASK="${TASK:-gptgear_stackbox}"   # or gptgear_stackbox_twohand (also: --task NAME)
COMMON=(--benchmark isaacsim-omnitec --env-root "$WS" --sim-python "$SIM_PYTHON")
LAUNCH=("$MCP_PYTHON" "$WS/scripts/claude_launcher.py")

# ROS setup scripts reference unset variables; source them before enabling nounset checks again.
set +u
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u
export PYTHONPATH="$WS:$GPT_GEAR_ROOT/src${PYTHONPATH:+:$PYTHONPATH}"

cmd="${1:-}"; shift || true
if [[ "$cmd" =~ ^(doctor|run|queue|summarize|smoke)$ && ! -d "$GPT_GEAR_ROOT/src/environments" ]]; then
  echo "[gptgear_claude] GPT-GEAR not found${GPT_GEAR_ROOT:+ at $GPT_GEAR_ROOT}; export GPT_GEAR_ROOT=/path/to/GPT-GEAR" >&2
  exit 2
fi
# --task NAME and --namespace NAME may appear anywhere after the command.
ARGS=()
while (($#)); do
  case "$1" in
    --task) TASK="${2:?--task needs a value}"; shift 2 ;;
    --task=*) TASK="${1#*=}"; shift ;;
    --real) export OMNITEC_TARGET=real; shift ;;
    --namespace) export OMNITEC_ROS_NAMESPACE="${2:?--namespace needs a value}"; shift 2 ;;
    --namespace=*) export OMNITEC_ROS_NAMESPACE="${1#*=}"; shift ;;
    *) ARGS+=("$1"); shift ;;
  esac
done
set -- "${ARGS[@]+"${ARGS[@]}"}"
[[ "${OMNITEC_TARGET:-sim}" == real ]] && echo "[gptgear_claude] target: REAL ROBOT (operator answers on task/operator_verdict; docs/hardware.md)" >&2
case "$cmd" in
  doctor)
    exec "${LAUNCH[@]}" doctor --task "$TASK" "${COMMON[@]}" "$@" ;;
  run)
    out="${1:?output directory required}"; shift
    exec "${LAUNCH[@]}" run "$TASK" "$out" "${COMMON[@]}" "$@" ;;
  queue)  # queue [CONFIG] OUTPUT_DIR [--run] [gpt-gear queue options] [claude options]
    cfg="$WS/configs/queues/isaacsim_omnitec_stack.json"
    [[ "$TASK" == gptgear_stackbox_twohand ]] && cfg="$WS/configs/queues/isaacsim_omnitec_stack_twohand.json"
    [[ "$TASK" == gptgear_boxinbox ]] && cfg="$WS/configs/queues/isaacsim_omnitec_boxinbox.json"
    [[ "$TASK" == gptgear_stackbox_wristcam ]] && cfg="$WS/configs/queues/isaacsim_omnitec_stack_wristcam.json"
    if [[ "${1:-}" == *.json ]]; then cfg="$1"; shift; fi
    out="${1:?output directory required}"; shift
    exec "${LAUNCH[@]}" queue "$cfg" "$out" "$@" ;;
  summarize)
    exec "${LAUNCH[@]}" summarize "$@" ;;
  *)
    sed -n '2,21p' "$0"; exit 2 ;;
esac
