"""GPT-GEAR native adapter for the Isaac Sim omnitec-bot tasks (stacking, box-in-tray).

All interaction with Isaac Sim goes through ROS 2 topics (see ros_client.py / layout.TOPICS):
joint_states + camera images in, joint position commands out. One ``execute`` call is one
native control step: a small end-effector delta solved with IK on the URDF, published as a
JointState command, then a settle wait and a fresh capture.

With OMNITEC_TARGET=real the same adapter drives the real robot over the same topics: the operator
places the boxes at the seed's layout and judges success over ROS (task/operator_query and
task/operator_verdict); see docs/hardware.md.
"""
from __future__ import annotations

import os
import threading
import time

import numpy as np
from PIL import Image

from control import delta
from control.profiles import control_profile
from perception.calibration import numeric_array

from . import layout as L
from .kinematics import OmnitecKinematics, mat_to_quat, quat_to_mat, rot_axis
from .ros_client import RosEnvClient

BENCHMARK = "isaacsim-omnitec"
CAMERAS = tuple(L.CAMERAS)  # scene_camera, left_wrist_camera, right_wrist_camera
BUDGET_UNIT = "ros_joint_command_step"
IK_POSITION_LIMIT = 0.008  # m; larger residuals mean the target is outside the workspace
# Residuals between the controller's position tolerance and IK_POSITION_LIMIT are accepted, but the arm
# can then only get that close: GPT-GEAR reports 'stalled' although it is at the closest reachable pose.
# robot_state.<arm>_reach_limit says so (see "Feedback" in prompts/control.md).
JOINT_LIMIT_MARGIN = 0.01  # rad; a joint this close to its limit counts as at the limit
SETTLE_TIMEOUT = 1.5  # simulation seconds per native step (sim clock, not wall time)
# Simulation seconds to let objects come to rest before confirming success (2026-12-18; before this,
# success was latched at the step it first held, so a box that tipped off right after release counted).
SUCCESS_SETTLE = 1.0
VIDEO_FPS = 10
BIAS_LIMIT = 0.06  # rad
# Real robot (wall-clock seconds). Servos are slower than the sim drives; override with
# $OMNITEC_SETTLE_TIMEOUT. Operator answers inside a step must come before GPT-GEAR's request timeout (600 s).
REAL_SETTLE_TIMEOUT = float(os.environ.get("OMNITEC_SETTLE_TIMEOUT") or 3.0)
REAL_HOME_TIMEOUT = 15.0
OPERATOR_STEP_TIMEOUT = 480.0
YES_NO = dict(yes=("y", "yes"), no=("n", "no"))
# <arm>_arm_camera_link (URDF) -> wrist camera pose in GPT-GEAR's GL convention. Not a correction to
# the URDF: camera_link is ROS-optical style (lens along +Z, image right +X, image down +Y), while
# camera_to_env_gl expects OpenGL style (lens along -Z, image up +Y). Converting between the two is a
# 180 deg turn about X; the same holds on the real robot. The 1 mm along the lens puts the Isaac Sim
# camera just outside the camera mesh (see omnitec_stack_env.py); it is negligible elsewhere.
WRIST_MOUNT = np.diag([1.0, -1.0, -1.0, 1.0])
WRIST_MOUNT[2, 3] = 0.001


def _check_intrinsics(topic, k, w, h, field="k"):
    """Fail early, naming the topic, if a camera the model uses has no usable pinhole calibration.
    k: the 3x3 intrinsics the adapter will use (camera_info.k, or p's 3x3 part for a rectified camera,
    named by ``field``). GPT-GEAR would reject a bad one anyway, but only at the start of the session
    and with a generic 'Invalid camera pinhole calibration'."""
    problem = None
    if w <= 0 or h <= 0:
        problem = f"image size is {w}x{h}"
    elif not np.any(k):
        problem = f"{field} is all zeros (the camera is not calibrated)"
    elif k[0, 0] <= 0 or k[1, 1] <= 0:
        problem = f"focal lengths fx={k[0, 0]:g}, fy={k[1, 1]:g} in {field} must be positive"
    elif not np.allclose(k[2], [0, 0, 1]):
        problem = f"last row of {field} (3x3 part) is {k[2].tolist()}, expected [0, 0, 1]"
    elif not (0 < k[0, 2] < w and 0 < k[1, 2] < h):
        problem = f"principal point ({k[0, 2]:g}, {k[1, 2]:g}) in {field} is outside the {w}x{h} image"
    if problem:
        raise ValueError(f"{topic} has no usable calibration: {problem}. Calibrate the camera; see "
                         "omniteclab-deployment's omniteclab_ros2_ws/docs/camera-calibration.md.")


def _pose(t):
    return np.r_[t[:3, 3], mat_to_quat(t[:3, :3])]


def _transform(pose):
    t = np.eye(4)
    t[:3, 3] = pose[:3]
    t[:3, :3] = quat_to_mat(pose[3:])
    return t


def arm_plane_yaw(arm, p):
    """Yaw of the arm plane at TCP position p: the only gripper yaw a 5-DoF arm can hold there."""
    xs, ys = L.SHOULDER_PIVOTS[arm]
    return float(np.arctan2(p[0] - xs, -(p[1] - ys)))


class IsaacOmnitecNative:
    def __init__(self, args):
        self.benchmark = BENCHMARK
        self.task = args.task  # GPT-GEAR's profile (camera set) depends on it for this benchmark
        self.control_profile = control_profile(BENCHMARK, args.task)
        self.owner = threading.get_ident()
        self.args = args
        self.identity = dict(task=args.task, seed=args.seed)
        self.ros_namespace = L.normalize_namespace()  # from $OMNITEC_ROS_NAMESPACE
        self.real = L.target() == "real"  # from $OMNITEC_TARGET
        self.operator = []  # real robot: every operator query and its answer
        self.aborted = self._final_asked = False
        self._abort_since = time.monotonic()
        self.action_count = self.initialization_steps = 0
        self.success = self.terminal = self.uncertain = self.closed = False
        self.grippers = dict(left="open", right="open")
        self.client = self.video = None
        self._camera_metadata = None
        self._video_only_cameras = set()  # optional cameras without calibration, already reported
        # Integral correction of steady-state drive error (gravity sag) per arm joint.
        self.bias = {arm: np.zeros(len(L.ARM_JOINTS)) for arm in L.ARMS}
        self.reach_limit = {arm: None for arm in L.ARMS}  # last commanded target only partly reachable
        self._ik_targets = {}
        try:
            if args.task not in L.TASKS:
                raise ValueError(f"unknown task {args.task}; expected one of {sorted(L.TASKS)}")
            self.scene = L.TASK_SCENE[args.task]
            if self.real and self.scene not in L.REAL_SCENES:
                raise ValueError(f"task {args.task} is not supported on the real robot yet "
                                 f"(scenes: {', '.join(L.REAL_SCENES)})")
            self.kin = OmnitecKinematics(L.URDF_PATH)
            self.layout = L.sample_layout(args.seed, self.scene)
            self.client = RosEnvClient(f"gptgear_{BENCHMARK.replace('-', '_')}", self.ros_namespace, real=self.real)
            # Real robot: only the model's cameras must exist; the others (e.g. a scene camera not yet
            # installed) are recorded in the video when present and shown as grey otherwise.
            self.required_cameras = tuple(self.control_profile["cameras"]) if self.real else CAMERAS
            self.client.wait_ready(timeout=60.0, cameras=self.required_cameras)
            # The model's cameras must be calibrated: check before the arms move or the operator places
            # boxes. Optional cameras are handled in _capture (an uncalibrated one is recorded in the video only).
            for camera in self.required_cameras:
                k, (h, w) = self.client.camera_info(camera)
                _check_intrinsics(self.client.topics[camera + "/info"], k, w, h,
                                  field="p" if L.rectified(camera, self.real) else "k")
            if self.real:
                self._real_reset()
            else:
                if self.client.scene != self.scene:
                    raise ValueError(
                        f"task {args.task} needs Isaac Sim scene '{self.scene}', but the sim on {self.ros_namespace} "
                        f"runs '{self.client.scene}'. Start it with: scripts/omnitec_stack_env.py --scene {self.scene}")
                self.client.reset(args.seed)
                time.sleep(0.5)
            self.instruction = L.instruction(args.task, self.layout["arm"])
            self.success = self._official_success()
            if self.success:
                raise ValueError("initial state already satisfies task; no policy episode available")
            self._capture(time.monotonic() - 1.0)
            if args.save_video:
                from execution.video import EpisodeVideo
                self.video = EpisodeVideo(args.output, args.image_size, VIDEO_FPS, CAMERAS)
                self.video.append([self.views[c]["rgb"] for c in CAMERAS])
        except BaseException:
            self.close()
            raise

    # ------------------------------------------------------------------ helpers
    def _owner(self):
        if threading.get_ident() != self.owner:
            raise RuntimeError("IsaacOmnitecNative must run on its owner thread")

    def _real_reset(self):
        """Real robot: both arms home with open grippers, then the operator places the boxes at this
        seed's layout and answers "ready" (or "abort")."""
        home = L.home_positions()
        self.client.command(home)
        self.client.wait_settled(home, timeout=REAL_HOME_TIMEOUT)
        fmt = lambda p: f"x={p[0]:+.3f} y={p[1]:+.3f}"  # noqa: E731
        boxes = {k: [round(float(v), 4) for v in self.layout[k][:3]] for k in L.SCENES[self.scene]}
        question = (f"seed {self.args.seed}: place the boxes (base_link, box centres, metres): "
                    + "; ".join(f"{k} {fmt(p)}" for k, p in boxes.items())
                    + f". Working arm: {self.layout['arm']}. Answer 'ready' when placed.")
        answer = self._ask("setup", question, dict(ready=("ready", "y", "yes")),
                           dict(seed=self.args.seed, task=self.args.task, arm=self.layout["arm"],
                                placement=self.layout.get("placement"), boxes_base_m=boxes))
        if answer != "ready":
            raise RuntimeError("operator aborted the episode setup")
        self._abort_since = time.monotonic()

    def _ask(self, kind, question, answers, details=None, timeout=None):
        details = dict(details or {}, step=self.action_count)
        answer = self.client.ask_operator(kind, question, answers, details, timeout)
        self.operator.append(dict(kind=kind, step=self.action_count, question=question, answer=answer,
                                  time=time.time()))
        if answer == "abort":
            self.aborted = True
        return answer

    def _official_success(self):
        """stack: red resting on blue, the working gripper open.
        boxinbox: red and green inside the upright tray, both grippers open (nothing still held).
        Real robot: the operator's latched verdict."""
        if self.real:
            return self.success
        poses = self.client.object_poses()
        if poses is None:
            raise RuntimeError("object poses unavailable")
        released = (all(g == "open" for g in self.grippers.values()) if self.scene == "boxinbox"
                    else self.grippers[self.layout["arm"]] == "open")
        return bool(L.task_success(self.scene, poses) and released)

    def _wait_sim(self, seconds):
        """Sleep for `seconds` of this sim's clock (wall time if no clock yet), capped at 20x in wall time."""
        now = self.client.sim_time
        if now() is None:
            now = time.monotonic
        start, wall_cap = now(), time.monotonic() + 20.0 * seconds
        while now() - start < seconds and time.monotonic() < wall_cap:
            time.sleep(0.02)

    def _arm_q(self, arm, joints=None):
        joints = joints or self.client.joint_positions()
        return np.array([joints[n] for n in L.joint_names(arm)])

    def _capture(self, after):
        self.joints = self.client.joint_positions()
        images = self.client.fresh_images(after, cameras=self.required_cameras)
        size = self.args.image_size
        views, metadata = {}, {}
        for camera in CAMERAS:
            if camera not in images:  # optional camera not published (real robot only)
                views[camera] = dict(rgb=np.full((size, size, 3), 96, np.uint8))
                continue
            rgb = images[camera]
            if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
                raise ValueError("invalid Isaac Sim RGB observation")
            if rgb.shape[:2] != (size, size):
                rgb = np.asarray(Image.fromarray(rgb).resize((size, size), Image.BILINEAR))
            if self._camera_metadata is None or camera not in self._camera_metadata:
                info = self.client.camera_info(camera)
                problem = None
                if info is None:
                    problem = f"camera_info missing for {camera}"
                elif not (info[0][0, 0] > 0 and info[0][1, 1] > 0):  # an uncalibrated driver publishes zeros
                    field = "p" if L.rectified(camera, self.real) else "k"
                    problem = f"camera_info for {camera} has no calibration ({field} is zero)"
                if problem:
                    if camera in self.required_cameras:
                        raise ValueError(f"{problem}; see omniteclab-deployment's "
                                         "omniteclab_ros2_ws/docs/camera-calibration.md")
                    # Optional camera (real robot, not one of the model's): recorded in the video only.
                    if camera not in self._video_only_cameras:
                        self._video_only_cameras.add(camera)
                        print(f"[cameras] {problem}: {camera} is recorded in the video only", flush=True)
                    views[camera] = dict(rgb=rgb)
                    continue
                k, (h, w) = info
                k = k.copy()
                k[0] *= size / w
                k[1] *= size / h
                sub, frame = L.CAMERAS[camera]
                if camera == "scene_camera":
                    cam = np.eye(4)
                    cam[:3, 3] = L.SCENE_CAMERA_EYE
                    cam[:3, :3] = quat_to_mat(L.look_at_quat_gl(L.SCENE_CAMERA_EYE, L.SCENE_CAMERA_TARGET))
                    reference = "environment"
                else:
                    arm = sub.split("_")[0]
                    cam = self.kin.camera_link_transform(arm, self._arm_q(arm, self.joints)) @ WRIST_MOUNT
                    reference = f"{arm}_ee"
                metadata[camera] = dict(intrinsic_K=k.tolist(), camera_to_env_gl=cam.tolist(),
                                        calibration_reference=reference,
                                        calibration_mount_signature=f"omnitec_bot:{frame}:f{L.WRIST_FOCAL if reference != 'environment' else L.SCENE_FOCALS[self.scene]}")
            else:
                metadata[camera] = self._camera_metadata[camera]
            views[camera] = dict(metadata[camera], rgb=rgb)
        self._camera_metadata = metadata
        self.views = views
        self.robot_state()

    # ------------------------------------------------------------------ native contract
    def robot_state(self):
        self._owner()
        state = dict(coordinate_frame="environment", environment_frame="robot_base_link",
                     quaternion_order="wxyz", pose_reference="omnitec_tcp_between_fingertips",
                     gripper_commands=dict(self.grippers), table_top_z_m=L.TABLE_Z_BASE)
        for arm in L.ARMS:
            q = self._arm_q(arm, self.joints)
            tcp = self.kin.tcp_transform(arm, q)
            pose = _pose(tcp)
            if not np.isclose(np.linalg.norm(pose[3:]), 1.0, atol=1e-4):
                raise ValueError("invalid measured EE quaternion")
            state[f"{arm}_ee_pose"] = pose.tolist()
            fl, fr = L.finger_names(arm)
            opening = (self.joints[fr] - L.GRIPPER_CLOSED["right_finger"]) / (
                L.GRIPPER_OPEN["right_finger"] - L.GRIPPER_CLOSED["right_finger"])
            state[f"{arm}_gripper"] = float(np.clip(opening, 0.0, 1.0))
            state[f"{arm}_joint_positions"] = {n: round(float(v), 4) for n, v in zip(L.joint_names(arm), q)}
            state[f"{arm}_shoulder_pivot_xy"] = list(L.SHOULDER_PIVOTS[arm])
            state[f"{arm}_arm_plane_yaw_rad"] = arm_plane_yaw(arm, pose[:3])
            if self.reach_limit[arm] is not None:
                state[f"{arm}_reach_limit"] = self.reach_limit[arm]
        return state

    def observe(self):
        self._owner()
        # Only the task's model cameras go to GPT-GEAR (and so to the model and observations/);
        # the episode video is recorded from all CAMERAS in _capture/execute.
        views = {c: self.views[c] for c in self.control_profile["cameras"]}
        return dict(instruction=self.instruction, robot_state=self.robot_state(),
                    views=views, captured_at=time.time())

    def status(self):
        self._owner()
        limit = self.args.max_native_steps
        return dict(terminal=self.terminal, success=self.success, action_count=self.action_count,
                    initialization_steps=0, decision_steps=self.action_count, step_limit=limit,
                    remaining_steps=max(0, limit - self.action_count), outcome_unknown=self.uncertain,
                    budget_unit=BUDGET_UNIT, **self.identity)

    def _solve(self, arm, control, state):
        pose = np.asarray(state[f"{arm}_ee_pose"])
        target = np.eye(4)
        target[:3, 3] = pose[:3] + control["dpos"]
        target[:3, :3] = quat_to_mat(delta.multiply(control["dquat"], pose[3:]))
        q0 = self._arm_q(arm, self.joints)
        q, pos_err, _ = self.kin.ik(arm, target, q0)
        limit = None
        if delta.POSITION_TOLERANCE < pos_err <= IK_POSITION_LIMIT:
            # Why the arm cannot get within tolerance. The IK trades a few mm of position for an
            # unreachable rotation (5-DoF), so the rotation residual alone does not show it: solve
            # once more for position only.
            lo, hi = self.kin.limits(arm)
            _, pos_only_err, _ = self.kin.ik(arm, target, q0, rot_weight=0.0)
            limit = dict(short_of_target_m=round(float(pos_err), 4),
                         joints_at_limit=[n for n, v, a, b in zip(L.ARM_JOINTS, q, lo, hi)
                                          if v <= a + JOINT_LIMIT_MARGIN or v >= b - JOINT_LIMIT_MARGIN],
                         rotation_unreachable=bool(pos_only_err <= delta.POSITION_TOLERANCE))
        return q, pos_err, limit

    def execute(self, commands):
        self._owner()
        if self.terminal or self.action_count >= self.args.max_native_steps:
            raise ValueError("Isaac Sim episode terminal")
        if self.real and self.client.abort_requested(self._abort_since):  # abort sent between steps: do not move
            self.aborted = self.terminal = True
            self.operator.append(dict(kind="abort", step=self.action_count, answer="abort", time=time.time()))
            return dict(success=False, failed_arm=None, error="operator_abort")
        if not isinstance(commands, list) or not 1 <= len(commands) <= 2:
            raise ValueError("expected one or two native arm commands")
        controls = {}
        for command in commands:
            if (not isinstance(command, dict) or command.get("type") != "delta_pose"
                    or command.get("frame") != "environment" or command.get("arm") not in L.ARMS
                    or command["arm"] in controls):
                raise ValueError("invalid native arm command")
            gripper = command.get("gripper")
            if gripper is not None and gripper not in ("open", "close"):
                raise ValueError("gripper must be open, close or null")
            controls[command["arm"]] = dict(
                dpos=delta.vector(command["dpos"], "dpos", delta.MAX_TRANSLATION),
                dquat=delta.quaternion(command["dquat"], "dquat", delta.MAX_ROTATION), gripper=gripper)

        state = self.robot_state()
        targets, failed, grippers = {}, [], dict(self.grippers)
        was_closed = self.grippers[self.layout["arm"]] == "close"
        self._ik_targets = {}  # only arms commanded in this step update their correction
        for arm, control in controls.items():
            moving = bool(np.any(control["dpos"]) or np.any(np.asarray(control["dquat"][1:])))
            if moving:
                q, pos_err, limit = self._solve(arm, control, state)
                if pos_err > IK_POSITION_LIMIT:
                    failed.append(arm)  # outside the workspace: hold this arm
                else:
                    self._ik_targets[arm] = q
                    lo, hi = self.kin.limits(arm)
                    self.reach_limit[arm] = limit
                    targets.update(zip(L.joint_names(arm), map(float, np.clip(q + self.bias[arm], lo, hi))))
            if control["gripper"] is not None:
                grippers[arm] = control["gripper"]
        for arm in L.ARMS:  # arms without new joint targets keep their previous position targets
            values = L.GRIPPER_OPEN if grippers[arm] == "open" else L.GRIPPER_CLOSED
            fl, fr = L.finger_names(arm)
            targets[fl], targets[fr] = values["left_finger"], values["right_finger"]
        try:
            self.grippers = grippers
            start = time.monotonic()
            self.client.command(targets)
            self.client.wait_settled(targets, timeout=REAL_SETTLE_TIMEOUT if self.real else SETTLE_TIMEOUT)
            self.action_count += 1
            released = was_closed and self.grippers[self.layout["arm"]] == "open"
            if self.real:
                if released:  # let the box come to rest before the operator judges it
                    self._wait_sim(SUCCESS_SETTLE)
            elif self._official_success():
                # A just-released box can still tip off; judge (and capture) only once it has come to
                # rest, so a box that falls after release is not latched as success.
                self._wait_sim(SUCCESS_SETTLE)
            self._capture(start)
            for arm, q in self._ik_targets.items():
                err = q - self._arm_q(arm, self.joints)
                self.bias[arm] = np.clip(self.bias[arm] + 0.8 * err, -BIAS_LIMIT, BIAS_LIMIT)
            if self.real:
                if self.client.abort_requested(self._abort_since):
                    self.aborted = True
                    self.operator.append(dict(kind="abort", step=self.action_count, answer="abort", time=time.time()))
                elif released:
                    answer = self._ask("release", f"{self.layout['arm']} gripper released after step "
                                       f"{self.action_count}: is the red box resting on the blue box? (y/n/abort)",
                                       YES_NO, timeout=OPERATOR_STEP_TIMEOUT)
                    self.success = answer == "yes"
            else:
                self.success = self._official_success()
            self.terminal = self.success or self.aborted or self.action_count >= self.args.max_native_steps
            if self.video is not None:
                self.video.append([self.views[c]["rgb"] for c in CAMERAS])
        except BaseException:
            self.uncertain = self.terminal = True
            raise
        return dict(success=not failed, failed_arm=failed[0] if failed else None,
                    error="target_outside_workspace:" + ",".join(failed) if failed else None)

    def ended(self):
        return self.status()["terminal"]

    def control_metadata(self):
        return dict(budget_unit=BUDGET_UNIT, step_limit=self.args.max_native_steps, initialization_steps=0,
                    target="real" if self.real else "sim", physics_steps_are_separate=not self.real, expert_screening=False, transport="ros2",
                    ros_namespace=self.client.namespace, joint_command_topic=self.client.topics["joint_command"])

    def finalize(self):
        self._owner()
        if self.real and not (self.success or self.aborted or self.uncertain or self._final_asked):
            self._final_asked = True  # finalize can run twice (model finish, then session end)
            answer = self._ask("final", f"episode over after {self.action_count} steps: is the red box resting on "
                               f"the blue box, with the {self.layout['arm']} gripper open? (y/n)",
                               YES_NO, timeout=OPERATOR_STEP_TIMEOUT)
            self.success = answer == "yes"
        self.terminal = True
        return dict(video=self.video.finish() if self.video is not None else dict(enabled=False, complete=False))

    def result(self, unused=None):
        self._owner()
        from execution.native_result import result
        if self.real:
            official = dict(check_success=self.success, current_check_success=self.success,
                            success_source="operator verdict over ROS (task/operator_verdict): 'y' after a release of "
                                           "the working gripper, or at the end of the episode",
                            target="real", operator=self.operator, operator_aborted=self.aborted,
                            active_arm=self.layout["arm"], scene=self.scene, expert_screening=False,
                            box_placement=self.layout.get("placement"),
                            requested_boxes_base={k: list(map(float, self.layout[k][:3])) for k in L.SCENES[self.scene]})
            value = result(self, official)
            value.update(expert_screening=False, budget_unit=BUDGET_UNIT)
            return value
        poses = self.client.object_poses()
        current = bool(poses is not None and L.task_success(self.scene, poses))
        source = {
            "stack": "red box on blue box (|dxy|<2 cm, dz=4 cm +/-1.2 cm), blue on table, placing gripper open",
            "boxinbox": "red and green box centres inside the tray walls (0.5 cm margin) and resting low "
                        "(not on a rim or on each other), tray upright (<15 deg), both grippers open",
        }[self.scene]
        official = dict(check_success=self.success, current_check_success=current,
                        success_source=source + f"; checked after objects settle {SUCCESS_SETTLE:g} s (sim time)"
                                                "; latched at the last native step",
                        success_settle_s=SUCCESS_SETTLE,
                        object_poses_base={k: v.tolist() for k, v in (poses or {}).items()},
                        active_arm=self.layout["arm"], scene=self.scene, expert_screening=False)
        if "placement" in self.layout:
            official.update(box_placement=self.layout["placement"])
        if "tray_placement" in self.layout:
            official.update(tray_placement=self.layout["tray_placement"], tray_needs_moving=self.layout["far"])
        value = result(self, official)
        value.update(expert_screening=False, budget_unit=BUDGET_UNIT)
        return value

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            if self.video is not None:
                self.video.finish()
        finally:
            if self.client is not None:
                self.client.close()
