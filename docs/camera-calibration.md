# Camera calibration guideline

[Back to README](../README.md)

How to calibrate the real robot's plain USB RGB cameras, from printing the targets to using the result.
The current calibration status (what the adapter trusts today) is in
[hardware.md](hardware.md#camera-calibration).

> **Status (2026-12-20):** a guideline only. None of these steps has been run on the robot yet, and the
> commands have not been tested here. Check parameter names against each package's README for your ROS 2
> distribution (Humble or Jazzy).

There are two stages, and the order matters:

| Stage | What it finds | Output | Who uses it |
|---|---|---|---|
| Lens calibration | Focal length, image centre, distortion | `k` and `d` in `camera_info` (a YAML file) | GPT-GEAR (`k`), and the marker detector |
| Hand-eye calibration | Where the camera sits on the robot | A transform (TF) | Replaces the URDF camera joint or the sim's scene camera pose |

Hand-eye calibration uses `k`: the marker detector needs it to turn pixels into a 3D pose. If `k` is
wrong, the hand-eye result is wrong too, so do the lens first.

The cameras on this robot:

| Camera | Topics (default namespace `/omnitec_bot`) | Hand-eye type | Marker fixed to |
|---|---|---|---|
| Left wrist | `left_arm/image_raw`, `left_arm/camera_info` | eye-in-hand | the table |
| Right wrist | `right_arm/image_raw`, `right_arm/camera_info` | eye-in-hand | the table |
| Scene | `scene_camera/image_raw`, `scene_camera/camera_info` | eye-on-base | the gripper |

Repeat stages 2–6 for each camera.

## 0. Prepare

**Print two targets.** Ready-to-print A4 PDFs are in [camera_calibration/](camera_calibration/):

| File | What it is | Paper | Values to use |
|---|---|---|---|
| [checkerboard_8x6_25mm_A4.pdf](camera_calibration/checkerboard_8x6_25mm_A4.pdf) | Checkerboard for the lens: 9×7 squares = **8×6 inner corners**, 25 mm squares | A4 landscape | `--size 8x6 --square 0.025` |
| [aruco_4x4_50_id0_100mm_A4.pdf](camera_calibration/aruco_4x4_50_id0_100mm_A4.pdf) | ArUco marker for hand-eye: `DICT_4X4_50`, **ID 0**, 100 mm black edge | A4 portrait | `marker_dict:=4X4_50`, ID 0 (TF frame `marker_0`), `marker_size:=0.10` |

Both are vector PDFs at exact scale. A plain checkerboard is the most reliable pattern with the ROS
calibrator. To make other sizes or IDs, edit and run
[camera_calibration/make_targets.py](camera_calibration/make_targets.py) (OpenCV 4.6 ArUco API and
matplotlib).

**Make them accurate:**

- Print at **100% / "Actual size"**, not "Fit to page". Each page has a 100 mm scale line: measure it
  after printing. If it isn't 100 mm, fix the printer setting rather than using the print.
- On the marker sheet, cut on or outside the dashed line so a white border stays around the marker.
- Glue them flat onto stiff board (foam board, acrylic or a printed plate). Paper that bends gives wrong
  poses.
- Use a matte finish so lights don't glare on them.
- **Measure one checker square and the marker's black edge with calipers.** You type these numbers in
  later; printers often shrink the page slightly.

You only need the marker's **size**, not its exact location. Hand-eye calibration solves for where the
marker is at the same time as where the camera is. The marker just has to stay perfectly still on the
table (or on the gripper) for the whole session.

**Lock the camera settings.** Autofocus and zoom change `k`, so turn them off and leave them off:

```bash
v4l2-ctl -d /dev/video0 --list-ctrls
```

```bash
v4l2-ctl -d /dev/video0 -c focus_automatic_continuous=0 -c focus_absolute=30
```

Control names differ between cameras (older drivers use `focus_auto`). Pick a focus value that's sharp at
the working distance. Also choose **one resolution** and never change it afterwards; `k` is only valid
for the resolution it was measured at. The robot's camera launch
(`omniteclab_bringup omnitec_bot_cameras.launch.py`) runs the wrist cameras at **1280×720, MJPG**, so
calibrate in exactly that mode.

With two identical wrist cameras, `/dev/video0` and `/dev/video2` can swap on reboot. Use the stable
paths under `/dev/v4l/by-id/` or `/dev/v4l/by-path/` instead.

## 1. Install

```bash
sudo apt install ros-$ROS_DISTRO-usb-cam ros-$ROS_DISTRO-camera-calibration ros-$ROS_DISTRO-image-proc ros-$ROS_DISTRO-aruco-opencv v4l-utils
```

`easy_handeye2` usually has to be built from source (github.com/marcoesposito1988/easy_handeye2) in a
colcon workspace, then sourced.

## 2. Run the camera driver

Example for the left wrist camera:

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args -r __ns:=/omnitec_bot/left_arm -p video_device:=/dev/v4l/by-id/<left-camera> -p image_width:=1280 -p image_height:=720 -p camera_name:=left_arm_camera -p frame_id:=left_arm_camera_optical_calib -p camera_info_url:=file://$HOME/.ros/camera_info/left_arm_camera.yaml -p pixel_format:=mjpeg2rgb
```

- **Stop the robot's camera launch first.** A camera can only be opened by one program at a time.
- `1280×720` with `pixel_format:=mjpeg2rgb` is the mode the robot's camera launch uses: the camera
  sends MJPEG and the driver publishes `rgb8`. Calibrate in the same mode you run: a different
  resolution, or YUYV instead of MJPEG, can frame the sensor differently, and then the calibration
  doesn't fit. (YUYV at 1280×720 also needs more than USB 2.0 can carry at 30 fps.) Avoid plain
  `yuyv` or `mjpeg`: they publish encodings the adapter ignores.
- COMMIT writes `~/.ros/camera_info/left_arm_camera.yaml`, the file the robot's camera launch loads
  (`left_gripper_camera_camera_info_file`), so after calibrating you only restart that launch.

- The namespace puts the topics where the adapter expects them (`/omnitec_bot/left_arm/image_raw` and
  `camera_info`).
- The YAML file doesn't exist yet; stage 3 creates it. If an older one exists for another resolution
  (for example 640×480), the driver may warn that the sizes don't match; that's expected until stage 3
  replaces it.
- `frame_id` is deliberately **not** `left_arm_camera_link`. See the TF note in stage 4.

Check that the driver really runs at 1280×720 before calibrating. This should print `1280`:

```bash
ros2 topic echo --once --field width /omnitec_bot/left_arm/camera_info
```

## 3. Lens calibration (produces `k`)

```bash
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 --ros-args -r image:=/omnitec_bot/left_arm/image_raw -r camera/set_camera_info:=/omnitec_bot/left_arm/usb_cam/set_camera_info
```

`--size` is the inner-corner count and `--square` is your measured square size in metres.

The second remap connects the calibrator to the driver, so **COMMIT** can save the result:

- The calibrator looks for a service named exactly `camera/set_camera_info`. A ROS 2 remap only matches a
  whole name, so `-r camera:=...` does **not** work: you must remap the full service name.
- `usb_cam` puts its service under its node name: `/omnitec_bot/left_arm/usb_cam/set_camera_info`, not
  `/omnitec_bot/left_arm/set_camera_info`. With the driver running, check the real name with
  `ros2 service list | grep set_camera_info`.

If the remap is wrong, the calibrator prints `Service camera/set_camera_info not found` and exits with
`RuntimeError: no camera service available`. Don't skip the check with `--no-service-check`: the window
would open, but COMMIT would have nowhere to send the result.

**Fisheye lens?** The wrist cameras have one. Read [Fisheye lenses](#fisheye-lenses) before you start:
start the calibrator with `--fisheye-fix-skew`, switch it to the fisheye model before CALIBRATE, and
keep the board out of the extreme image corners (a sample there can make CALIBRATE fail).

1. Move the checkerboard all over the image: near, far, at the edges and corners, and tilted. Keep going
   until the **X, Y, Size and Skew** bars are all green. Hold the board still for a moment in each pose:
   a sample is only taken when the board isn't moving fast and the pose is new enough.
   - **Size** only scores how *big* the board gets; holding it far away doesn't help. It turns green once
     the board fills about 16% of the image area (about 40% of the width and of the height). Bring it
     closer, keeping it fully in view and sharp. If the corners stop being detected up close, the board is
     usually blurred by the locked focus: move back until detection returns, or set the focus a little
     nearer and start the lens calibration again.
   - **Y** scores how far the board's *centre* travels between the top and bottom of the image, and needs
     70% of that range. Hold the board so it almost touches the top edge, then the bottom edge, fully in
     view, at a few distances. A 1280×720 (16:9) image has little room vertically, so Y is usually the
     hardest bar; a smaller (farther) board has more room to move.
   - The terminal prints each accepted sample, for example
     `*** Added sample 12, p_x = ..., p_y = 0.08, p_size = 0.41, ...`. You want samples with `p_y` near 0
     and near 1, and at least one with `p_size` around 0.4.
2. Click **CALIBRATE** and wait. It unlocks once all bars are green **or** after 40 samples. If a bar
   won't go green, collecting 40 varied samples is fine: judge the result by the `lin.` check in the
   next step.
3. Check **`lin.`** in the window. After CALIBRATE, the bars on the right are replaced by `lin.` and a
   number. The calibrator removes the lens distortion from the live image using the new result, and `lin.`
   is how far (in pixels) the board's corners then lie from straight lines. It shows `?` when the board
   isn't detected. Hold the board flat in several places, **especially near the edges and corners** where
   distortion is largest. **A few tenths of a pixel is good** (a rule of thumb, not an official limit). If
   it stays near 1 px or more, especially at the edges, redo it with sharper images and better coverage.
   Also check the `K = [...]` line printed in the terminal against the table below.

   This calibrator version (`camera_calibration` 5.0.13, Jazzy) does not show the reprojection error for a
   single camera: it computes it and throws it away. To get that number, compute it afterwards from the
   images and result in the SAVE backup.
4. Click **SAVE** first, then **COMMIT**. COMMIT closes the calibrator, so SAVE has to come first.
   - **SAVE** writes a backup to `/tmp/calibrationdata.tar.gz`: the sample images, `ost.yaml` and
     `ost.txt`. Nothing uses it, and each SAVE overwrites it, so copy it out of `/tmp` (for example to
     `~/.ros/camera_info/left_arm_camera_calibrationdata.tar.gz`) before the next camera.
   - **COMMIT** sends the result to the driver, which writes the YAML at its `camera_info_url`. This is the
     one the robot uses.

   **Success:** the terminal prints the result (`D =`, `K =` and a YAML-style block) and the window closes.
   It then ends with a traceback, `RuntimeError: Context must be initialized before it can be shutdown`.
   That's harmless: a bug in this calibrator version, which shuts ROS down twice after a successful
   COMMIT. **Failure:** rows of `!!!!` and the window stays open (possibly with an `AttributeError`
   traceback, from another bug in its error message). Either way, confirm by checking that the file was
   just written:

   ```bash
   ls -l ~/.ros/camera_info/
   ```

   If COMMIT failed, copy `ost.yaml` from the SAVE backup to that path by hand and set its `camera_name`.
5. Restart the driver and check the result:

```bash
ros2 topic echo --once /omnitec_bot/left_arm/camera_info
```

`k` is `[fx, s, cx, 0, fy, cy, 0, 0, 1]`, where `s` is the skew (normally 0). Healthy values:

| Check | Healthy value |
|---|---|
| `width`, `height` | The resolution you stream |
| `k` | Not all zeros. All zeros means the driver found no calibration file. |
| `fx` vs `fy` | Nearly equal, within about 1% |
| `cx`, `cy` | Close to `width/2` and `height/2`, usually within a few % |
| Skew, `k[1]` | 0. Fisheye: non-zero unless you use `--fisheye-fix-skew` (see below). Not the same as the window's Skew bar, which measures how tilted the board was |
| `fx` | Roughly `(width/2) / tan(HFOV/2)`, from the camera's horizontal field of view. Fisheye: roughly `(width/2) / (HFOV/2)` with the angle in radians |
| `distortion_model`, `d` | `plumb_bob` with 5 small values. Fisheye: `equidistant` with 4 values |

GPT-GEAR uses only `k`, `width` and `height` from `camera_info`, so `k` must come from this step: a
plain USB camera has no factory calibration. For a fisheye lens that isn't enough; see below.

### Fisheye lenses

A fisheye lens bends the image far more than the normal (pinhole) lens model can describe, so it needs
its own model and some extra steps.

The wrist cameras are Waveshare **IMX335 5MP USB Camera (B)**: 2592×1944 (4:3) sensor, fixed focus,
**175° diagonal** field of view, distortion "< -36%" (from its
[wiki](https://www.waveshare.com/wiki/IMX335_5MP_USB_Camera_(B))). The pinhole model can't describe a
view that wide, so use the fisheye model. Fixed focus also means the focus commands in stage 0 don't
apply; still keep one resolution (1280×720, see stage 0). The spec gives no horizontal figure; an early
fisheye calibration at 640×480 gave about 130° horizontal and 108° vertical. 1280×720 is a 16:9 mode
of a 4:3 sensor, so it may show less vertically; the 1280×720 calibration gives the real figures.

1. **Select the fisheye model before CALIBRATE.** There is no command-line option for it. The calibration
   window has a slider labelled `Camera type: 0 : pinhole 1 : fisheye`: move it to **1**. It only works
   once the first image has appeared; before that the calibrator prints
   `Cannot change camera model until the first image has been received`. The slider only matters when you
   click CALIBRATE, so samples collected before you moved it still count.

   > **Warning: moving the slider after CALIBRATE changes nothing until you click CALIBRATE again.** The
   > slider only chooses which model the calibrator *uses*; it doesn't fit the samples again. Until you
   > click CALIBRATE, `lin.` removes distortion with the new model's formulas but the old model's numbers,
   > so it's meaningless (it can look better or worse), and the displayed image doesn't change. **Don't
   > COMMIT in that state:** the YAML would get the new model's name with the old model's values (for
   > example `plumb_bob` with 4 fisheye values), and everything that reads it would undistort wrongly.
   > After moving the slider, always click CALIBRATE again before you judge `lin.` or COMMIT.

   To compare the two models fairly, run CALIBRATE with each and check `lin.` with the board **near the
   edges and corners**, not only in the middle. The board is detected mostly in the less-distorted centre,
   so a pinhole fit can score well there and still be badly wrong at the edges. A pinhole model also
   can't represent a view much wider than about 120°. On a fisheye, also compare `fx` with `fy`: they
   should match (see the table), and a pinhole fit that can't describe the lens often pulls them apart.
2. **Cover the edges well, but stay out of the extreme corners.** Most of the distortion is near the
   image border, and an edge that is never sampled is guessed. Keep the board fully in view and bring it
   close to the left, right, top and bottom edges, and partway into each corner. Keep tilts moderate (up
   to about 45°).

   **Don't push the board deep into the four diagonal corners.** Before it fits anything, OpenCV's fisheye
   calibration starts from a rough guess, `f = width/π` (about 407 px at 1280 wide). That guess puts the
   image's far corners, about 734 px from the centre, beyond 90° off-axis, where it breaks. A sample
   there, or one with a very steep tilt or a tiny, distant board, stops the whole calibration with:

   ```text
   cv2.error: ... (-215:Assertion failed) fabs(norm_u1) > 0 in function 'InitExtrinsics'
   ```

   OpenCV can't skip a bad sample, and the calibrator can't delete one. Its calibration thread dies, the
   window sits there with no result, and clicking CALIBRATE again fails the same way. Close the
   calibrator (Ctrl+C), start it again and collect new samples. If it keeps happening, record the image
   while you collect (`ros2 bag record /omnitec_bot/left_arm/image_raw`), so you can play it back into the
   calibrator instead of holding the board up again.
3. **Add `--fisheye-fix-skew`.** Without it the fisheye fit also estimates skew (`k[1]`, the second value
   of `k`). A real sensor has none, so a non-zero value only absorbs noise; one run without the flag gave
   `-1.78`. The flag keeps it at 0:

   ```bash
   ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 --fisheye-fix-skew --ros-args -r image:=/omnitec_bot/left_arm/image_raw -r camera/set_camera_info:=/omnitec_bot/left_arm/usb_cam/set_camera_info
   ```

   The fisheye model fits 4 distortion values (`--fisheye-k-coefficients`, default 4). If the last two
   values of `d` come out large with alternating signs, the edges were probably undersampled: collect
   more samples near the edges and corners before you lower that number.
4. **Check the result** with `lin.` as above, then with the fisheye rows of the table: `distortion_model`
   should be `equidistant`, with 4 values in `d`.
5. **Rectify the image before anything uses it.** The marker detector (stage 4) and GPT-GEAR both assume
   a pinhole camera, so the raw fisheye image with its `k` gives wrong 3D poses, worst towards the edges.
   `image_proc`'s rectify node uses `camera_info` to publish a distortion-free `image_rect`. That image
   goes with the camera matrix in `p` (its first 3×3 part), not with `k`.

   ```bash
   sudo apt install ros-$ROS_DISTRO-image-proc
   ```

   The robot's camera launch starts a rectify node for each wrist camera (`rectify:=true`, the default)
   and publishes `left_arm/image_rect` and `right_arm/image_rect`. To try it with the stage 2 `usb_cam`
   driver instead, run one by hand:

   ```bash
   ros2 run image_proc rectify_node --ros-args -r __ns:=/omnitec_bot/left_arm -r image:=image_raw
   ```

   This should publish `/omnitec_bot/left_arm/image_rect`. View it in `rqt_image_view`: straight edges in
   the scene should look straight. Rectifying cuts off the outer part of the fisheye view. How much is set
   by the calibrator's **scale** slider, before COMMIT: for a fisheye, the calibrator divides the focal
   length in `p` by (1 + scale). At 0 (the default) `p` equals `k`, and the rectified image keeps the view
   within `2·atan((width/2)/fx)` horizontally (`width` 1280). Higher values keep more of the view, with
   less detail in the centre and stretched, partly empty corners.

**On the real robot the adapter reads the wrist cameras rectified.** It subscribes to
`<arm>/image_rect` and uses `p` from `camera_info` (`layout.REAL_RECTIFIED_CAMERAS`), so **the rectify
nodes must be running** whenever the adapter runs, not only during calibration; the robot's camera launch
starts them. Without them the adapter waits for `image_rect` and then stops with a list of the missing
topics. The
scene camera and the sim are unchanged (`image_raw` with `k`). The sim's wrist cameras are pinhole
cameras with about 70° HFOV (`layout.WRIST_FOCAL`), so the real rectified views are still wider than the
sim's.

## 4. Marker detection

Use `aruco_opencv`'s detector (`aruco_tracker_autostart`). **Don't use `aruco_ros`:** Jazzy's version
(5.0.x) has no setting for the marker type, and its ArUco library has no `4X4_50` type, so it never
detects the provided marker. `aruco_opencv` uses OpenCV's marker types, with `4X4_50` as its default.

Keep these running, each in its own terminal:

1. **The stage 2 camera driver.** Its `frame_id` (`left_arm_camera_optical_calib`) matters:
   `aruco_opencv` has no camera-frame setting and takes the frame from the image. The robot's camera
   launch uses `left_arm_camera_link`, a URDF frame, which breaks TF (see the TF note below). To use that
   launch instead, start it with `left_gripper_camera_frame:=left_arm_camera_optical_calib` and use its
   topic names below.
2. **A rectify node** (as in stage 3's fisheye section):

   ```bash
   ros2 run image_proc rectify_node --ros-args -r __ns:=/omnitec_bot/left_arm -r image:=image_raw
   ```

3. **The detector:**

   ```bash
   ros2 run aruco_opencv aruco_tracker_autostart --ros-args -p cam_base_topic:=/omnitec_bot/left_arm/image_rect -p image_is_rectified:=true -p marker_dict:=4X4_50 -p marker_size:=0.10 -p publish_tf:=true
   ```

   - `cam_base_topic` is the image topic. It finds `camera_info` in the same namespace
     (`/omnitec_bot/left_arm/camera_info`) by itself.
   - `marker_size` is the black edge you measured with calipers, in metres (`0.10` if the PDF printed
     exactly).
   - These settings are read only at start-up, so restart the detector to change them.

It detects every marker of that type in view. The marker's pose is published on `/aruco_detections`
(`markers[].marker_id`, `markers[].pose`, in the camera frame), and as the TF frame **`marker_0`** (for
ID 0) under the image's frame, `left_arm_camera_optical_calib`.

**Use the rectified image** with `image_is_rectified:=true`. The detector then uses `p` and no
distortion, which is correct for `image_rect`. On the raw image it would use `k` and `d` with OpenCV's
pinhole distortion formula; a fisheye's 4 `equidistant` values would be misread as that model, giving
wrong poses. **For a fisheye this is required**; for the other cameras it is simply the safe choice.

Test it:

- View `/aruco_tracker/debug` in `rqt_image_view` (it's published only while something watches it). You
  should see the marker outlined, with axes drawn on it.
- **Distance check:** put the marker 50 cm straight in front of the lens, measured with a tape. Then
  `ros2 topic echo /aruco_detections` should show `markers[0].pose.position.z` close to `0.50`, within
  1–2%. If not, check `marker_size`, then go back to stage 3.

**TF note:** the URDF already has `left_arm_camera_link`. If the detector used that name too, the frame
would have two parents (the URDF and the calibration) and TF breaks. That's why the detector uses the
separate `..._optical_calib` name.

## 5. Hand-eye calibration (produces the TF)

`robot_state_publisher` must be running with the URDF and live `/omnitec_bot/joint_states`, so the TF
from `base_link` down to the gripper exists.

**Wrist camera (eye-in-hand).** Fix the marker to the table. The effector frame is the link the camera is
mounted on, `<arm>_arm_Spicilist_Gripper`:

```bash
ros2 launch easy_handeye2 calibrate.launch.py calibration_type:=eye_in_hand name:=left_arm_camera_calib robot_base_frame:=base_link robot_effector_frame:=left_arm_Spicilist_Gripper tracking_base_frame:=left_arm_camera_optical_calib tracking_marker_frame:=marker_0
```

**Scene camera (eye-on-base).** Fix the marker rigidly to a gripper with a bracket that can't wobble, use
`calibration_type:=eye_on_base`, set `robot_effector_frame` to that gripper's link, and use the scene
camera's frame names.

In the GUI:

1. Move the arm with teleop or jogging (easy_handeye2 doesn't move it for you). Wait until it has fully
   stopped, check the marker is detected, and click **Take Sample**.
2. Collect **15–20 samples**. **Rotate the wrist 20–40° around different axes** between samples, not just
   shifting position; too little rotation is the most common cause of a poor result. Keep the marker
   30–80 cm from the camera.
3. Click **Compute**, look at the result, then **Save**. It's stored under
   `~/.ros2/easy_handeye2/calibrations/left_arm_camera_calib.calib`.

What the result means:

- **Eye-in-hand:** `<arm>_arm_Spicilist_Gripper → camera optical frame`.
- **Eye-on-base:** `base_link → scene camera optical frame`.

## 6. Check and use the result

**Publish it** while testing:

```bash
ros2 launch easy_handeye2 publish.launch.py name:=left_arm_camera_calib
```

**Touch test:** detect the marker, transform its centre into `base_link`, jog the gripper tip onto it and
compare. Repeat from 3 different arm poses. **Under about 1 cm** is good.

**Compare with the URDF.** The wrist result is directly comparable with the URDF joint
`<arm>_arm_camera_fixed_joint` (parent `<arm>_arm_Spicilist_Gripper`), whose origin today is
`xyz="0 -0.0681 0.1071" rpy="-2.3562 0 3.1416"`. `camera_link` is already ROS-optical style (lens along +Z,
image right +X, image down +Y), the same convention as the detector's optical frame. The difference is how
far off the URDF was.

**Make it permanent.** The adapter does not read calibration files or TF yet
([hardware.md](hardware.md#camera-calibration)), so for now:

- **Wrist cameras:** copy the calibrated transform into the origin of `<arm>_arm_camera_fixed_joint` in
  the URDF the adapter loads. `WRIST_MOUNT` stays as it is, because it only converts ROS-optical to
  GPT-GEAR's OpenGL convention.
- **Scene camera:** set `layout.SCENE_CAMERA_EYE` to the calibrated position, and
  `layout.SCENE_CAMERA_TARGET` to a point along the camera's +Z axis from there. An eye/target pair can't
  express roll around the viewing axis, so mount the scene camera level (image horizon parallel to the
  table).

Keep the `.calib` files: they are the measured record, and a later adapter change could load them
directly.

## When to redo it

| Change | Redo |
|---|---|
| Resolution, focus or zoom changed | Stage 3 (lens), then stage 5 (hand-eye) |
| Camera bumped, loosened or remounted | Stage 5 (hand-eye), about 10 minutes |
| Camera replaced, even with the same model | Everything |

Keep the printed targets and the marker bracket so a redo is quick.
