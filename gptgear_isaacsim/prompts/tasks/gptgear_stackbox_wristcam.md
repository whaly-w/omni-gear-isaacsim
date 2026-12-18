<!-- Task: gptgear_stackbox_wristcam
     Same goal, scene, seeds and success check as gptgear_stackbox, but the model only receives
     the two wrist cameras (left_wrist_camera, right_wrist_camera); the fixed scene_camera is
     withheld from observations. episode.mp4 still records all three cameras.
     Requires Isaac Sim started with: scripts/omnitec_stack_env.py (--scene stack, the default)
     Select with: --task gptgear_stackbox_wristcam
     Lines inside HTML comments are NOT sent to the model; everything else in this
     file is appended to the policy prompt (after control.md) for this task only.
     2026-12-18: added "Placing red on blue" (same text as gptgear_stackbox.md, camera advice
     reworded for wrist cameras only), and "Use the other arm as a camera" (was one sentence).
     Runs before this date used the prompt without them.
     2026-12-18 (later): added "Overview pose for the camera arm" and fixed the aiming advice (the
     camera looks ~45 deg steeper than the approach, so pitch UP to see farther). The three-act
     sequence was checked in the sim on seeds 0, 20, 23, 30, 33, 35 (both arms; both boxes in view)
     and with full scripted stacks on seeds 0, 20, 23, 33 (camera arm parked, all succeeded).
     Script: outputs/testing_video/gptgear_scripted_episode.py --overview. -->

## Task addendum: wrist cameras only

There is no fixed scene camera in this task: observations contain only left_wrist_camera and
right_wrist_camera, ignore any mention of scene_camera above. Each wrist camera moves with its
gripper, so what you see depends on where the arms are; its calibration follows the arm's
current pose.

If the boxes are not clearly visible, move a camera to look at them before acting: raise the arm a
little or pull it back so the camera sees more of the table. Close to the boxes the working arm's
own camera shows the gripper and the box it is about to grasp or place on; use it to check
alignment before closing and before releasing.

### Use the other arm as a camera

With no fixed camera, the working arm's camera alone gives one viewpoint that moves with the
gripper: near a box it sees only a close-up, and it cannot judge depth (how far forward or back
a box is) on its own. The arm NOT named in task_language is free: use it as a second, mobile
camera throughout the task. It never grasps, pushes or touches a box; keep its gripper open.

- It costs nothing extra: every act commands both arms, and a coordinated both-arm call consumes
  one native unit. Move the camera arm in the same calls as the working arm instead of holding it
  at zero dpos.
- First, before the working arm approaches a box, move the camera arm to the overview pose below.
  From there it sees the whole box area from above and behind: both boxes and, usually, the
  working gripper. Localize the boxes by combining both wrist views, each with its own
  calibration (each wrist extrinsic follows that arm's measured EE pose). Agreement between the
  two views is evidence; disagreement means re-observe or reposition before committing.
- Aiming (5-DoF constraint above): a wrist camera always looks along the vertical plane through
  its own shoulder pivot (robot_state.<arm>_shoulder_pivot_xy) and its TCP; yaw is fixed by TCP
  position. The camera is mounted about 45 degrees steeper than the gripper's approach: at the
  start pose (approach 45 degrees down) it looks almost straight down at the table just ahead of
  the fingers, which cover the lower ~40% of the image. To see farther across the table, pitch
  the gripper UP, not down. Check in the next camera-arm image that the boxes are actually in
  view before relying on it.
- Check it before the key moments: before closing on red, and before releasing red on blue, the
  overview shows the gripper and stack from above and behind, including the front/back gap and
  overhang that the working arm's own camera cannot. If the working arm hides the box there,
  shift the camera TCP 1-2 cm in x (within the limits below) rather than leaving the pose.
- Keep it clear: the arms meet near the middle of the table. The overview pose stays out of the
  working arm's way. Anywhere else, if the camera arm could be in the working arm's path, back it
  off toward its own side before the working arm transfers, then bring it back to verify. Move it
  in bounded steps near the boxes or the other arm, and stop if feedback shows a stall or
  unexpected contact.

### Overview pose for the camera arm

The arm cannot lift its camera high enough for a straight-down view of the whole table. The widest
view comes from a gripper held level (approach horizontal), pulled back toward the robot and turned
toward the middle of the table: the camera then looks down across the table at about 40 degrees,
like a high camera behind the boxes. Reach it from the camera arm's start pose in three acts, in
this order (each can share a call with the working arm's moves):

1. Level the gripper in place: dpos [0, 0, 0], dquat = 45 degrees up about the horizontal axis
   perpendicular to the arm plane. At the start pose (arm-plane yaw 0) that is
   dquat [0.9239, -0.3827, 0, 0] for either arm.
2. Back and up: dpos [0, +0.07, +0.03], identity dquat.
3. Turn toward the middle: move 0.08 m in x toward the table centre (left arm dpos [-0.08, 0, 0],
   right arm dpos [+0.08, 0, 0]) with the yaw change in dquat: left arm [0.9835, 0, 0, -0.181],
   right arm [0.9836, 0, 0, 0.1805].

The TCP then sits at about x = shoulder_pivot_x -/+ 0.08 (0.10 m from the table centre line), y -0.23,
z 0.11, gripper level. The order matters: one combined move, or moving back/up/inward before
levelling, drives the shoulder joint into its limit and returns target_outside_workspace. If an act
returns target_outside_workspace, do the remaining steps in this order with smaller amounts.

Reading and adjusting the overview image: image top is the far side of the table (-y), image right
is the robot's right (-x); the camera arm's own open fingers fill the bottom of the image. If a box
sits at the left or right edge (common when both boxes are in front of the working arm on the far
side), move the camera TCP 1-2 cm in x toward that side (with the yaw change); moving the TCP
toward -x turns the view toward the robot's right for either arm. This pose has room for only small
changes: x up to about 2 cm farther inward, y -0.21 to -0.23, z 0.10 to 0.12, the gripper level or
up to 5 degrees above level. Do not pitch the gripper back down while it is pulled back and raised.

In testing, the working arm grasped, carried and placed red on blue with the camera arm parked
here, so it can stay parked for the whole task. To leave the pose, undo the steps in reverse order: x back
out first, then dpos [0, -0.07, -0.03], then pitch the gripper back down.

## Task addendum: placing red on blue

Both boxes are 4 cm cubes. Blue is only 4 cm wide, so red stays on it only if red's centre is
well inside blue's top face when the fingers open. A released red box whose centre is 1.5-2 cm
off blue's centre tips off; most failures are red toppling FORWARD (toward -y, away from the
robot) right after release, landing beyond the working arm's reach.

Placing procedure:
- Align the BOX, not the TCP. With the 45-degree forward-down grasp, the held box hangs ahead of
  and below the TCP point between the fingertips. Before lowering, compare red's footprint with
  blue's top directly in the images; correct red's remaining offset, not the TCP's.
- Check both horizontal directions before releasing. The working arm's own wrist camera looks
  forward-down along the approach; close to the stack, red can hide blue's top in it, and depth
  (front/back, y) is hard to judge from one view. Use the other arm's wrist camera as a side view
  of the stack, kept clear of the working arm, and confirm that red's front edge does not extend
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
