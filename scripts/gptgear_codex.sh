#!/usr/bin/env bash
# Run GPT-GEAR against the Isaac Sim omnitec-bot environment with Codex as the policy
# (communication via ROS 2 topics; scripts/gptgear_claude.sh is the same with Claude Code).
#
# 1) In one terminal, start Isaac Sim (GUI or --headless):
#      $ISAAC_SIM_DIR/python.sh scripts/omnitec_stack_env.py
# 2) In another terminal:
#      scripts/gptgear_codex.sh doctor
#      scripts/gptgear_codex.sh smoke  outputs/isaac_smoke  [--seed 0]   # no model: one hold step
#      scripts/gptgear_codex.sh run    outputs/isaac_run_0  [--seed 0] [gpt-gear run options]
#      scripts/gptgear_codex.sh queue  outputs/isaac_queue  [--run]       # seeds 0-19, success rate
#      scripts/gptgear_codex.sh summarize outputs/isaac_queue
#
# Task: --task gptgear_stackbox (default, one arm) or --task gptgear_stackbox_twohand
# (other arm used as a moving camera), --task gptgear_stackbox_wristcam (model sees only the two
# wrist cameras), or --task gptgear_boxinbox (red + green boxes into a tray;
# needs Isaac Sim started with --scene boxinbox). queue picks the matching configs/queues file.
# Several sims at once: start each with --namespace NAME and add the same --namespace NAME here
# (or export OMNITEC_ROS_NAMESPACE=NAME). Default namespace: omnitec_bot.
#
# Real robot instead of Isaac Sim: --real (or export OMNITEC_TARGET=real); see docs/hardware.md.
# Environment overrides: GPT_GEAR_ROOT, ROS_DISTRO, SIM_PYTHON, OMNITEC_ROS_NAMESPACE, OMNITEC_TARGET.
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
TASK="${TASK:-gptgear_stackbox}"   # or gptgear_stackbox_twohand (also: --task NAME)
COMMON=(--benchmark isaacsim-omnitec --env-root "$WS" --sim-python "$SIM_PYTHON")

# ROS setup scripts reference unset variables; source them before enabling nounset checks again.
set +u
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u
export PYTHONPATH="$WS:$GPT_GEAR_ROOT/src${PYTHONPATH:+:$PYTHONPATH}"

cmd="${1:-}"; shift || true
if [[ "$cmd" =~ ^(doctor|run|queue|summarize|smoke)$ && ! -d "$GPT_GEAR_ROOT/src/environments" ]]; then
  echo "[gptgear_codex] GPT-GEAR not found${GPT_GEAR_ROOT:+ at $GPT_GEAR_ROOT}; export GPT_GEAR_ROOT=/path/to/GPT-GEAR" >&2
  exit 2
fi
# --namespace NAME (anywhere after the command) selects which simulation to talk to.
ARGS=()
while (($#)); do
  case "$1" in
    --real) export OMNITEC_TARGET=real; shift ;;
    --namespace) export OMNITEC_ROS_NAMESPACE="${2:?--namespace needs a value}"; shift 2 ;;
    --namespace=*) export OMNITEC_ROS_NAMESPACE="${1#*=}"; shift ;;
    --task) TASK="${2:?--task needs a value}"; shift 2 ;;
    --task=*) TASK="${1#*=}"; shift ;;
    *) ARGS+=("$1"); shift ;;
  esac
done
set -- "${ARGS[@]+"${ARGS[@]}"}"
[[ "${OMNITEC_TARGET:-sim}" == real ]] && echo "[gptgear_codex] target: REAL ROBOT (operator answers on task/operator_verdict; docs/hardware.md)" >&2
[[ -n "${OMNITEC_ROS_NAMESPACE:-}" ]] && echo "[gptgear_codex] ROS namespace: /${OMNITEC_ROS_NAMESPACE#/}" >&2
case "$cmd" in
  doctor)
    exec "$GPT_GEAR_ROOT/.venvs/codex-mcp/bin/gpt-gear" doctor --task "$TASK" "${COMMON[@]}" "$@" ;;
  run)
    out="${1:?output directory required}"; shift
    exec "$GPT_GEAR_ROOT/.venvs/codex-mcp/bin/gpt-gear" run "$TASK" "$out" "${COMMON[@]}" "$@" ;;
  queue)  # queue [CONFIG] OUTPUT_DIR [--run] [gpt-gear queue options]
    cfg="$WS/configs/queues/isaacsim_omnitec_stack.json"
    [[ "$TASK" == gptgear_stackbox_twohand ]] && cfg="$WS/configs/queues/isaacsim_omnitec_stack_twohand.json"
    [[ "$TASK" == gptgear_boxinbox ]] && cfg="$WS/configs/queues/isaacsim_omnitec_boxinbox.json"
    [[ "$TASK" == gptgear_stackbox_wristcam ]] && cfg="$WS/configs/queues/isaacsim_omnitec_stack_wristcam.json"
    if [[ "${1:-}" == *.json ]]; then cfg="$1"; shift; fi
    out="${1:?output directory required}"; shift
    exec "$GPT_GEAR_ROOT/.venvs/codex-mcp/bin/gpt-gear" queue "$cfg" "$out" "$@" ;;
  summarize)
    exec "$GPT_GEAR_ROOT/.venvs/codex-mcp/bin/gpt-gear" summarize "$@" ;;
  smoke)
    out="$(realpath -m "${1:?output directory required}")"; shift
    exec "$SIM_PYTHON" -u -m gptgear_isaacsim.simulator "$TASK" "$out" --smoke "${COMMON[@]}" "$@" ;;
  *)
    sed -n '2,22p' "$0"; exit 2 ;;
esac
