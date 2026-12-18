<!-- Task: gptgear_boxinbox
     Put the red and the green 4 cm box into an open-top tray. In one third of the seeds
     (seed % 3 == 2) the tray starts far on the opposite side: out of the working arm's reach,
     so the other arm must first push/drag it closer. That fact is deliberately NOT stated to
     the model; it must judge reachability from the images and the geometry below.
     Requires Isaac Sim started with: scripts/omnitec_stack_env.py --scene boxinbox
     Select with: --task gptgear_boxinbox
     Lines inside HTML comments are NOT sent to the model; everything else in this
     file is appended to the policy prompt (after control.md) for this task only. -->

## Task addendum: boxes into the tray

Objects: a red and a green 4 cm cube, and a slate-grey open-top tray, 12 cm x 12 cm outside,
with walls rising 3 cm above its floor (rim at about z = 0.026 in the environment frame).
The tray is light and slides on the table. The task_language names the arm that can reach the
two cubes (the working arm).

Success requires, at the same time: both cubes resting inside the tray walls (not on a rim,
not on top of each other: the two cubes fit side by side), the tray upright on the table, and
both grippers opened (nothing still held).

Reach: at table height each arm reaches roughly 0.40 m horizontally from its own shoulder pivot
(robot_state.<arm>_shoulder_pivot_xy), slightly more about 5 cm higher. A point farther than that
is outside that arm's workspace (target_outside_workspace). Judge from the images and calibration
whether the working arm can bring a cube over the tray interior. If the tray is beyond the working
arm's reach but within the other arm's, use the other arm to move the tray toward the working arm
first, then place the cubes.

Moving the tray: push or drag it with a gripper. A dependable way: close the gripper, lower it
straight down at the CENTRE of the tray until the fingertips are a little above the tray floor
(TCP about z = 0.02), then move horizontally toward where the tray should go; after a couple of
centimetres the leading jaw meets the inner wall and pushes the tray along. The closed jaws are
about 6 cm across, so do not lower the gripper near a wall: a jaw landing on or outside the wall
straddles it and tips the tray over when you move. Move in bounded steps, verify in the images that
the tray follows and stays flat, then lift the gripper straight out before using it elsewhere. Do
not push the tray into the cubes or the robot base.

Placing a cube: carry it with its bottom above the rim, move it over the tray interior, lower it
until its bottom is just above the rim, and open the gripper; then retreat upward before moving
sideways so the fingers do not drag the cube or tray. The interior is about 10.8 cm across, so two
4 cm cubes fit side by side with little spare room: put the first one against one side, and check
in the images where it actually came to rest (a released cube can slide a couple of centimetres)
before choosing the spot for the second one, beside it rather than on top of it.
