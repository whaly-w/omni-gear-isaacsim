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
| [aruco_4x4_50_id0_100mm_A4.pdf](camera_calibration/aruco_4x4_50_id0_100mm_A4.pdf) | ArUco marker for hand-eye: `DICT_4X4_50`, **ID 0**, 100 mm black edge | A4 portrait | dictionary `4X4_50`, `marker_id` 0, `marker_size` 0.10 |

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
for the resolution it was measured at. See [hardware.md](hardware.md) for why square images are best.

With two identical wrist cameras, `/dev/video0` and `/dev/video2` can swap on reboot. Use the stable
paths under `/dev/v4l/by-id/` or `/dev/v4l/by-path/` instead.

## 1. Install

```bash
sudo apt install ros-$ROS_DISTRO-usb-cam ros-$ROS_DISTRO-camera-calibration ros-$ROS_DISTRO-aruco-ros v4l-utils
```

`easy_handeye2` usually has to be built from source (github.com/marcoesposito1988/easy_handeye2) in a
colcon workspace, then sourced.

## 2. Run the camera driver

Example for the left wrist camera:

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args -r __ns:=/omnitec_bot/left_arm -p video_device:=/dev/v4l/by-id/<left-camera> -p image_width:=640 -p image_height:=480 -p camera_name:=left_arm_camera -p frame_id:=left_arm_camera_optical_calib -p camera_info_url:=file://$HOME/.ros/camera_info/left_arm_camera.yaml
```

- The namespace puts the topics where the adapter expects them (`/omnitec_bot/left_arm/image_raw` and
  `camera_info`).
- The YAML file doesn't exist yet; stage 3 creates it.
- `frame_id` is deliberately **not** `left_arm_camera_link`. See the TF note in stage 4.

## 3. Lens calibration (produces `k`)

```bash
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 --ros-args -r image:=/omnitec_bot/left_arm/image_raw -r camera:=/omnitec_bot/left_arm
```

`--size` is the inner-corner count and `--square` is your measured square size in metres.

1. Move the checkerboard all over the image: near, far, at the edges and corners, and tilted. Keep going
   until the **X, Y, Size and Skew** bars are all green.
2. Click **CALIBRATE** and wait.
3. Check the reprojection error (how well the fitted lens model matches the images). **Under about
   0.5 px is good.** If it's higher, redo it with sharper, steadier images.
4. Click **COMMIT**. This writes the YAML file through the driver. **SAVE** also keeps a backup at
   `/tmp/calibrationdata.tar.gz`.
5. Restart the driver and check the result:

```bash
ros2 topic echo --once /omnitec_bot/left_arm/camera_info
```

`k` is `[fx, 0, cx, 0, fy, cy, 0, 0, 1]`. Healthy values:

| Check | Healthy value |
|---|---|
| `width`, `height` | The resolution you stream |
| `k` | Not all zeros. All zeros means the driver found no calibration file. |
| `fx` vs `fy` | Nearly equal, within about 1% |
| `cx`, `cy` | Close to `width/2` and `height/2`, usually within a few % |
| `fx` | Roughly `(width/2) / tan(HFOV/2)`, from the camera's horizontal field of view |
| `d` | Small values |

GPT-GEAR uses only `k`, `width` and `height` from `camera_info`, so `k` must come from this step: a
plain USB camera has no factory calibration.

## 4. Marker detection

Run the `aruco_ros` single-marker node (`single.launch.py`) with:

- `marker_id` 0
- `marker_size` your measured size in metres (`0.10` for the provided PDF if it printed exactly)
- dictionary `DICT_4X4_50` (some versions take this as a `dictionary` parameter, others default to
  `ARUCO_MIP_36h12`, so set it explicitly)
- the camera's `image_raw` and `camera_info` topics
- `camera_frame` `left_arm_camera_optical_calib`
- `marker_frame` a name such as `aruco_marker`

Argument names differ between versions, so check its launch file.

Test it:

- View the debug image in `rqt_image_view`. You should see axes drawn on the marker.
- **Distance check:** put the marker 50 cm from the camera, measured with a tape, and compare it with the
  distance the node reports. They should agree within 1–2%. If not, go back to stage 3.

**TF note:** the URDF already has `left_arm_camera_link`. If the detector used that name too, the frame
would have two parents (the URDF and the calibration) and TF breaks. That's why the detector uses the
separate `..._optical_calib` name.

## 5. Hand-eye calibration (produces the TF)

`robot_state_publisher` must be running with the URDF and live `/omnitec_bot/joint_states`, so the TF
from `base_link` down to the gripper exists.

**Wrist camera (eye-in-hand).** Fix the marker to the table. The effector frame is the link the camera is
mounted on, `<arm>_arm_Spicilist_Gripper`:

```bash
ros2 launch easy_handeye2 calibrate.launch.py calibration_type:=eye_in_hand name:=left_arm_camera_calib robot_base_frame:=base_link robot_effector_frame:=left_arm_Spicilist_Gripper tracking_base_frame:=left_arm_camera_optical_calib tracking_marker_frame:=aruco_marker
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
