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
     Script: outputs/testing_video/gptgear_scripted_episode.py --overview.
     2026-12-21: added "When the views do not match the expected setup" (search, then an overview
     before acting) and the "Side view" for the edge layout (seeds 40-49: robot at the table's front
     edge, boxes close to the base between the arms, where the overview pose above looks away from
     them and no straight-down view is reachable). The side-view sequence was checked with the
     kinematics on all of 40-49 (at least one box in view on every seed, both on most) and in the sim
     with scripted stacks on all ten (camera gripper closed; camera arm back to start when a box is
     within 8 cm). With the gripper open, or moving 5 cm inward, it pushed boxes (seeds 43, 46); parked
     within 8 cm of a box it was hit by the working arm (seeds 46, 48).
     Script: gptgear_scripted_episode.py --edge-overview.
     2026-12-21 (later): stalls no longer read as "stop": gpt-6.2-sol ended 5 of 10 edge seeds right
     after a camera-arm stall 3-4 mm short (shoulder_lift at its limit near y -0.15). control.md now
     explains stalls and robot_state.<arm>_reach_limit. -->

## Task addendum: wrist cameras only

There is no fixed scene camera in this task: observations contain only left_wrist_camera and
right_wrist_camera, ignore any mention of scene_camera above. Each wrist camera moves with its
gripper, so what you see depends on where the arms are; its calibration follows the arm's
current pose.

If the boxes are not clearly visible, move a camera to look at them before acting: raise the arm a
little or pull it back so the camera sees more of the table. Close to the boxes the working arm's
own camera shows the gripper and the box it is about to grasp or place on; use it to check
alignment before closing and before releasing.

### When the views do not match the expected setup

Do not assume the layout. Before planning any grasp, look at both start images and check that they
show what you expect: the table top, and the red and blue boxes on it. If they do not (no boxes in
either view, only a strip of table, the table's edge with the floor beyond it, or mostly the robot's
own red base rails), the scene is set up differently: do not act on assumptions and do not call
finish. Find the boxes first, then get an overall view of the work station before the working arm
moves toward a box.

What a wrist camera can see: it looks past its own fingers, which cover the bottom ~40% of the
image, and the image bottom is the side toward that arm's shoulder. So a camera sees only ground
farther from its own shoulder than its TCP; it cannot look back under its own shoulder, and the
arms hang from about 0.35 m above the table, so neither arm can lift its camera high enough for a
straight-down view of the whole table.

Searching:
- Move in bounded steps (a few cm, or 10-15 degrees), both arms in the same calls, and after each
  call say what each camera now shows. Keep the arms clear of each other and of the base rails. A
  stall is not a reason to end the episode: read it as described under "Feedback" (a reach limit a
  few mm short means the arm got there; a stall cm short means contact, so back off).
- To look farther out across the table, pitch a gripper UP (see the overview pose below).
- To look at the area close to the robot, between the two arms, use the other arm's camera from
  the side: an arm reaching toward the centre looks across the area on its own side of the centre.
- If the start views show the table's edge with the floor just beyond the fingers, the robot is at
  the edge of the table: the boxes are behind the cameras, close to the base between the arms and
  the red base rails. Use the side view below.
- Once you see a box, localize it with both cameras (each with its own calibration) before acting.

### Side view for boxes close to the base

When the boxes are near the robot base between the arms (robot at the table's edge), the overview
pose below looks away from them; use this instead. It parks the camera arm right next to its own
base rail, about 5 cm above the table, looking across the area on its side of the centre. In that layout
the working arm reaches across the centre, so its boxes are on the camera arm's side, where this
view looks. From the camera arm's start pose, in this order:

0. Close the camera arm's gripper (gripper "close", zero motion). Open, its fingers spread about
   9 cm sideways toward the boxes and push boxes near the rail out of place on the way in; closed
   it is about 2 cm wide. It still never grasps or touches a box.
1. Pitch the gripper 30 degrees up in place: dpos [0, 0, 0], dquat [0.9659, -0.2588, 0, 0] (either arm).
2. Toward the robot, slightly inward and down: left arm dpos [-0.03, +0.10, -0.03],
   dquat [0.9967, 0, 0, -0.0817]; right arm dpos [+0.03, +0.10, -0.03], dquat [0.9966, 0, 0, 0.083].
3. Further toward the robot: dpos [0, +0.10, 0], left arm dquat [0.9956, 0, 0, -0.0933],
   right arm dquat [0.9951, 0, 0, 0.0991].

Do not move it farther inward than this: the path then passes too close to boxes near the rail. The TCP then sits at about x = +/-0.145 (the camera arm's side), y -0.10, z 0.05,
gripper about 15 degrees below level; the image shows the boxes in the upper half, with the base rails as reference
lines. A box near the centre line or close to the rail may be cut off at the image edge; combine
with the working arm's own camera.

This pose is inside the box area, so use it to localize the boxes, then check the clearance: if red
or blue is within about 8 cm (horizontally) of the camera arm's TCP, the working arm's gripper will
hit the camera gripper there. Before the working arm moves toward the boxes, take the camera arm back
to its start pose, where it is clear of the working arm: undo the acts in reverse order, dpos
[0, -0.10, 0], then back outward (left arm [+0.03, -0.10, +0.03], right arm
[-0.03, -0.10, +0.03]), then pitch 30 degrees down again, dquat [0.9659, 0.2588, 0, 0]; each with
the opposite yaw change of the act it undoes, and open its gripper again at the start pose. With
both boxes farther than 8 cm away, the camera arm can stay parked here, gripper closed, while the
working arm grasps and places. Do not move it toward the boxes.

### Use the other arm as a camera

With no fixed camera, the working arm's camera alone gives one viewpoint that moves with the
gripper: near a box it sees only a close-up, and it cannot judge depth (how far forward or back
a box is) on its own. The arm NOT named in task_language is free: use it as a second, mobile
camera throughout the task. It never grasps, pushes or touches a box; keep its gripper open
(except in the side view above, where it is closed to stay narrow).

- It costs nothing extra: every act commands both arms, and a coordinated both-arm call consumes
  one native unit. Move the camera arm in the same calls as the working arm instead of holding it
  at zero dpos.
- First, before the working arm approaches a box, move the camera arm to the overview pose below
  (or to the side view above, if the boxes are close to the base).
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
  in bounded steps near the boxes or the other arm; on a stall cm short or unexpected contact, stop
  that motion and back off (a reach limit a few mm short is fine).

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
