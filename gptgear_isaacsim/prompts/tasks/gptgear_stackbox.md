<!-- Task: gptgear_stackbox
     Stack red on blue with the arm in front of the boxes (baseline, single arm).
     Select with: --task gptgear_stackbox
     Lines inside HTML comments are NOT sent to the model; everything else in this
     file is appended to the policy prompt (after control.md) for this task only.
     2026-12-18: added "Placing red on blue" (same text in gptgear_stackbox_twohand.md). Before
     this, the baseline prompt was control.md alone; runs before this date are not comparable. -->

## Task addendum: placing red on blue

Both boxes are 4 cm cubes. Blue is only 4 cm wide, so red stays on it only if red's centre is
well inside blue's top face when the fingers open. A released red box whose centre is 1.5-2 cm
off blue's centre tips off; most failures are red toppling FORWARD (toward -y, away from the
robot) right after release, landing beyond the working arm's reach.

Placing procedure:
- Align the BOX, not the TCP. With the 45-degree forward-down grasp, the held box hangs ahead of
  and below the TCP point between the fingertips. Before lowering, compare red's footprint with
  blue's top directly in the images; correct red's remaining offset, not the TCP's.
- Check both horizontal directions in suitable views. The scene camera looks back at the robot:
  it shows left/right (x) offset well but front/back (y) offset poorly. Check front/back with a
  wrist view that looks down onto the stack, and confirm that red's front edge does not extend
  past blue's front edge. When unsure, err slightly toward the robot (+y) rather than forward.
- Aim for red's centre within about 5 mm of blue's centre in both x and y, edges roughly flush.
- Hover with red's bottom about 2 cm above blue's top, correct the offset there, then lower
  straight down (z only, translation_step about 0.002-0.003) until red's bottom is just above or
  touching blue's top. Do not press down or slide red across blue's top.
- Open with zero motion (dpos zero, identity rotation). Do not move the arm forward or down while
  the fingers open or right after; any retreat goes straight up first (+z), then back (+y).
- If red visibly tips, slides or lands off blue, re-grasp it if it is reachable and retry the
  placement with a corrected offset. If it lies beyond the working arm's reach (roughly 0.40 m
  horizontally from that arm's shoulder pivot at table height), do not keep reaching for it:
  call finish with the observed state instead of spending the budget.
