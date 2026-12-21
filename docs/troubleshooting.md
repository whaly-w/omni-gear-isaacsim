# Troubleshooting

[Back to README](../README.md)

## Port already in use

**Symptom:** `simulator exited before session readiness`, and `server.log` ends with
`Address already in use`.

Another GPT-GEAR run holds the session port. Find it with `ss -ltnp | grep ':809'` and pass a free
one with `--port 8093`.

## Scene mismatch

**Symptom:** `task gptgear_boxinbox needs Isaac Sim scene 'boxinbox', but the sim ... runs 'stack'`.

Restart the sim with `--scene boxinbox`, or run a stacking task. See
[simulation.md](simulation.md#scenes).

## The model ends at once

**Symptom:** 0 native steps and a one-frame video, or a few steps and then nothing.

The model called `finish` after the first look, or gave up after one failed move. This is the model,
not a setup fault (seen with `gpt-6-luna` at `medium`; in the runs that stopped at once it used
under 200 reasoning tokens).
Try `--codex-reasoning-effort high`, or a different model. It still counts as a valid failure.

`gpt-6-luna`, twohand seed 0: 41 steps, then `finish` with red still beside blue
(`outputs/stackbox_twohand_0_luna6_1`):

![gpt-6-luna giving up on twohand seed 0](evidence/luna-twohand-seed0-fail.gif)

### After a `stalled` act

If the model finishes right after an act whose `per_arm` feedback says `stalled`, check
`final_dist_m`. A few mm usually means the target was just out of reach, not blocked; the model
should carry on (`robot_state.<arm>_reach_limit` says so). Several cm short means contact. Before
2026-12-21 the prompts read "stop if feedback shows a stall", and `gpt-6.2-sol` ended 5 of the 10
edge seeds that way ([results.md](results.md#edge-layout-wrist-cameras-only-stalls-2026-12-21)).

`gpt-6-luna` on edge seed 42 also ended early, without a stall, halfway through the side view
(`outputs/stackbox_wristcam_42_luna6_0`).

## `episode video incomplete`

`result.json` reports this when the model ended its reply without calling `finish`, so the episode
was never closed. Same advice as above.

## Timeouts waiting for images or a reset

The sim is too slow, usually from three or more sims, or something else on the GPU. Run fewer at
once ([running.md](running.md#running-several-simulations)).
