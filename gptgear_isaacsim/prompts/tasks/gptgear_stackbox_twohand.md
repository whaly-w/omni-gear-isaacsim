<!-- Task: gptgear_stackbox_twohand
     Stack red on blue with one arm; the other arm is a moving camera.
     Select with: --task gptgear_stackbox_twohand
     Lines inside HTML comments are NOT sent to the model; everything else in this
     file is appended to the policy prompt (after control.md) for this task only.
     2026-12-18: added "Placing red on blue" (same text as gptgear_stackbox.md, plus the
     camera-arm side view). Runs before this date used the prompt without it. -->

## Task addendum: two-hand stacking (working arm + camera arm)

The arm named in task_language as within reach of the boxes is the WORKING arm: it alone
grasps, transfers and places. The other arm is the CAMERA arm: its wrist camera is a mobile
second viewpoint for localizing the boxes. The camera arm never grasps, pushes or touches a
box; keep its gripper open.

Moving the camera arm costs nothing extra: every act commands both arms, and a coordinated
both-arm call consumes one native unit. Move it in the same calls as the working arm
whenever a better second view would help, instead of holding it at zero dpos.

Aiming the camera arm (5-DoF constraint above): its wrist camera always looks along the
vertical plane through its own shoulder pivot (robot_state.<arm>_shoulder_pivot_xy) and its
TCP; yaw is fixed by TCP position, pitch is free. To look at a target point, place the camera
arm's TCP on the horizontal line from its shoulder pivot toward the target, stopping about
0.10-0.15 m short of it and roughly 0.08-0.15 m above the table, then pitch down toward the
target. Include the yaw change psi(p0 + dpos) - psi(p0) in dquat as usual. Verify in the next
camera-arm image that the boxes are actually in view before relying on it.

Using the second view:
- Before the grasp, and again before the place, check box position and the working
  gripper's alignment in BOTH wrist views plus the scene camera. Use each view's own
  calibration (the camera arm's extrinsic follows its measured EE pose). Agreement between
  views is evidence; disagreement means re-observe or reposition before committing.
- Keep the camera arm clear of the working arm and its transfer path. If it could be in the
  way (the arms meet near the centre of the table), back it off toward its own side before
  the working arm transfers or places, then bring it back to verify.
- Viewpoint changes are bounded, evidence-based actions like any other: small steps near
  the boxes or the other arm; on a stall cm short or unexpected contact, stop that motion and back
  off (a reach limit a few mm short is fine, see "Feedback").
- At the end, the camera arm can provide the final verification view of red resting on blue.

## Task addendum: placing red on blue

Both boxes are 4 cm cubes. Blue is only 4 cm wide, so red stays on it only if red's centre is
well inside blue's top face when the fingers open. A released red box whose centre is 1.5-2 cm
off blue's centre tips off; most failures are red toppling FORWARD (toward -y, away from the
robot) right after release, landing beyond the working arm's reach.

Placing procedure:
- Align the BOX, not the TCP. With the 45-degree forward-down grasp, the held box hangs ahead of
  and below the TCP point between the fingertips. Before lowering, compare red's footprint with
  blue's top directly in the images; correct red's remaining offset, not the TCP's.
- Check both horizontal directions in suitable views. Here the camera arm is the main tool:
  aim it so it sees the stack from the side, where red's front/back overhang on blue shows. The scene camera looks back at the robot:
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
