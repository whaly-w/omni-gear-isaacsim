"""Shared, dependency-free definition of the omnitec-bot stacking environment.

Imported by both sides of the ROS boundary:
  * the Isaac Sim scene (scripts/omnitec_stack_env.py), which builds and runs the world;
  * the GPT-GEAR adapter (gptgear_isaacsim.native), which only talks ROS 2.

Units: metres / radians. "base" = omnitec-bot base_link frame (the GPT-GEAR environment frame).
Quaternions are wxyz.
"""
from __future__ import annotations

import math
import os
import random
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[1]
URDF_PATH = WORKSPACE / "omnitec-robot-urdf" / "omnitec-bot-description" / "omnitec-bot-description.urdf"
ROBOT_USD = WORKSPACE / "assets" / "omnitec_bot" / "omnitec-bot-description" / "omnitec-bot-description.usda"

INSTRUCTION = "Stack the red box on top of the blue box."
# Task name -> task_language template ({arm}: arm in front of the boxes, {other}: the other arm).
# Both tasks share the same scene, layouts and success check; they differ only in instructions.
TASKS = {
    "gptgear_stackbox": INSTRUCTION + " Both boxes are within reach of the {arm} arm.",
    "gptgear_stackbox_twohand": INSTRUCTION + " Both boxes are within reach of the {arm} arm, which does the"
    " grasping and placing. Use the {other} arm as a mobile camera: move it so its wrist camera views"
    " the boxes from a second angle to help localize them; it must never touch the boxes.",
}
TASKS["gptgear_boxinbox"] = ("Put both the red box and the green box inside the open-top tray."
                              " The red and green boxes are within reach of the {arm} arm.")
TASKS["gptgear_stackbox_wristcam"] = TASKS["gptgear_stackbox"]  # same goal, wrist cameras only
TASK_NAME = "gptgear_stackbox"  # default task

# Scenes are what Isaac Sim builds (scripts/omnitec_stack_env.py --scene NAME); several tasks may
# share one. The object order is the order of task/object_poses.
SCENES = {
    "stack": ("red", "blue"),
    "boxinbox": ("red", "green", "tray"),
}
TASK_SCENE = {"gptgear_stackbox": "stack", "gptgear_stackbox_twohand": "stack",
              "gptgear_stackbox_wristcam": "stack", "gptgear_boxinbox": "boxinbox"}
DEFAULT_SCENE = "stack"


def instruction(task: str, arm: str) -> str:
    if task not in TASKS:
        raise ValueError(f"unknown task {task}; expected one of {sorted(TASKS)}")
    return TASKS[task].format(arm=arm, other="left" if arm == "right" else "right")

# ----------------------------------------------------------------------------- world layout
TABLE_SIZE = (1.2, 0.8)
TABLE_HEIGHT = 0.75
ROBOT_WORLD_POS = (0.0, 0.2, TABLE_HEIGHT + 0.01)  # base_link origin in world; base frame axes = world axes
TABLE_Z_BASE = -0.01  # table top in the base frame

BOX_SIZE = 0.04
BOX_MASS = 0.05
BOX_FRICTION = (1.0, 0.9)  # static, dynamic
BOX_COLORS = {"red": (0.85, 0.08, 0.08), "blue": (0.08, 0.25, 0.85), "green": (0.10, 0.65, 0.15),
              "tray": (0.30, 0.33, 0.38)}  # slate grey: contrasts with the table

# Open-top tray (boxinbox scene). Origin = centre of its bottom face, resting on the table.
TRAY_OUTER = 0.12  # outer width and depth
TRAY_WALL = 0.006  # wall thickness
TRAY_FLOOR = 0.006  # floor thickness
TRAY_HEIGHT = 0.036  # total height (walls rise 3 cm above the floor)
TRAY_MASS = 0.15
TRAY_FRICTION = (0.5, 0.4)  # static, dynamic: light enough to push or drag across the table
TRAY_INNER_HALF = TRAY_OUTER / 2 - TRAY_WALL


def sample_layout(seed: int, scene: str = DEFAULT_SCENE) -> dict:
    """Object poses (base frame) for an episode seed in the given scene."""
    if scene == "boxinbox":
        return sample_boxinbox_layout(seed)
    if scene != "stack":
        raise ValueError(f"unknown scene {scene}; expected one of {sorted(SCENES)}")
    return sample_stack_layout(seed)


def sample_boxinbox_layout(seed: int) -> dict:
    """Red + green 4 cm boxes in front of one arm (the working arm), plus an open-top tray.

    Seeds with seed % 3 == 2 put the tray FAR on the opposite side: outside the working arm's
    reach (it cannot get any drop point inside the tray) but inside the other arm's, which can
    drag it toward the middle; the other arm in turn cannot reach the small boxes. All other
    seeds put the tray next to the boxes, toward the middle or outward, within the working
    arm's reach. Verified with the URDF kinematics for picks, drops and the drag path.
    """
    rng = random.Random(seed)
    arm = rng.choice(ARMS)
    xs = SHOULDER_PIVOTS[arm][0]
    out = 1 if arm == "left" else -1  # +x is the robot's left: "outward" from the working arm
    z = TABLE_Z_BASE + BOX_SIZE / 2
    red = (xs + rng.uniform(-0.015, 0.015), rng.uniform(-0.37, -0.35), z)
    green = (xs + rng.uniform(-0.015, 0.015), rng.uniform(-0.44, -0.42), z)
    far = seed % 3 == 2
    if far:
        tray = (-out * rng.uniform(0.33, 0.37), rng.uniform(-0.38, -0.34), TABLE_Z_BASE)
        placement = "far"
    elif rng.random() < 0.5:
        tray = (xs - out * rng.uniform(0.15, 0.17), rng.uniform(-0.40, -0.36), TABLE_Z_BASE)
        placement = "middle"
    else:
        tray = (xs + out * rng.uniform(0.15, 0.17), rng.uniform(-0.40, -0.36), TABLE_Z_BASE)
        placement = "outward"
    return {"red": red, "green": green, "tray": tray, "arm": arm, "far": far, "tray_placement": placement}


def stack_placement(seed: int) -> str:
    """Stack-scene layout family of a seed: 20-29 'centre', 30-39 'centre_side', 40-49 'edge', else 'front'."""
    if 20 <= seed <= 29:
        return "centre"
    if 30 <= seed <= 39:
        return "centre_side"
    if 40 <= seed <= 49:
        return "edge"
    return "front"


# Robot base origin, y in the table frame (table centre = 0, front edge at -TABLE_SIZE[1]/2).
# The base's two side rails (aluminium profiles) end 0.30 m in front of base_link; 'edge' puts those
# front ends flush with the table's front edge, so the robot faces out over the edge.
ROBOT_TABLE_Y = 0.2  # every layout family except 'edge'
RAIL_FRONT_EXTENT = 0.30
ROBOT_TABLE_Y_EDGE = -0.4 + RAIL_FRONT_EXTENT  # -TABLE_SIZE[1] / 2 + RAIL_FRONT_EXTENT


def robot_table_y(layout: dict) -> float:
    return layout.get("robot_table_y", ROBOT_TABLE_Y)


def table_world_xy(layout: dict) -> tuple[float, float]:
    """Table centre in the world. The sim keeps the robot fixed at ROBOT_WORLD_POS and moves the table
    instead, so 'robot at the table edge' only changes where the table sits relative to the robot."""
    return 0.0, ROBOT_WORLD_POS[1] - robot_table_y(layout)


# The table's front edge is at y = -0.30 in the 'edge' layout: box centres stay >= 3 cm inside it.
EDGE_BOX_MIN_Y = -RAIL_FRONT_EXTENT + 0.03


def edge_box_ok(arm: str, x: float, y: float) -> bool:
    """Box centre (base frame) usable in the 'edge' layout for this working arm.

    Region of the user's range x in [-0.4, 0.4], y in [-0.3, 0] that the arm reaches with the IK
    (grasp at table height, hover over the other box and lift 7 cm; gripper 45-90 deg down) and that
    keeps the box and fingers clear of the base: rails at |x| 0.145-0.165 up to y = -0.30, crossbar and
    post at y ~ 0; the table's front edge at y = -0.30. The arms are mounted ~0.35 m up, so each one cannot work under its own shoulder:
    between the rails it reaches only the far side of the centre line, plus a front strip on its own
    side outside the rails. ox = x toward the arm's own side.
    """
    ox = x if arm == "left" else -x
    between = abs(x) <= 0.095 and EDGE_BOX_MIN_Y <= y <= -0.06 and ox <= -0.07 - 0.6 * (y + 0.05)
    own_front = 0.215 <= ox <= 0.38 and EDGE_BOX_MIN_Y <= y <= -0.25
    return between or own_front


def edge_box_yaw(arm: str, x: float, y: float) -> float:
    """Box yaw (rad, about +z) whose faces line up with the arm's gripper at (x, y); in (-pi/4, pi/4]."""
    xs, ys = SHOULDER_PIVOTS[arm]
    yaw = math.atan2(x - xs, -(y - ys))
    return (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4


def object_quat(layout: dict, name: str) -> tuple[float, float, float, float]:
    """Initial orientation (wxyz) of an object: a yaw from layout['yaw'] if given, else identity."""
    yaw = layout.get("yaw", {}).get(name, 0.0)
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def sample_stack_layout(seed: int) -> dict:
    """Box centres (base frame), the working arm and the layout family, for an episode seed.

    front        both boxes in front of the working arm (within +-1.5 cm of its shoulder plane),
                 clear of the base rails (y < -0.33): red nearer the robot, blue farther.
    centre       both boxes side by side in the middle of the table (x = +-4..4.5 cm, y -0.38..-0.37),
                 random left/right order; the working arm is the one on red's side. Both arms reach
                 both boxes, but grasping red on the far side of the centre turns the fingers ~31 deg
                 to its faces (5-DoF: gripper yaw = arm-plane yaw) and pushes it away instead of
                 gripping it (seeds 22 and 26 failed in the sim); placing at that angle is fine.
    centre_side  one box (red or blue, random) in the middle, the other in front of one arm;
                 that arm, which reaches both, is the working arm.
    All verified reachable with the gripper pitched 45 deg down: grasp, place on the other box and
    carrying a box 12 cm up anywhere (the base rails run at x = +-0.155 up to y = -0.30; the centre is
    clear). A side box nearer than y -0.39 cannot be carried over at that height, hence the ranges.
    """
    rng = random.Random(seed)
    arm = rng.choice(ARMS)
    x0 = SHOULDER_PIVOTS[arm][0]
    z = TABLE_Z_BASE + BOX_SIZE / 2
    placement = stack_placement(seed)
    if placement == "centre":
        side = rng.choice((-1, 1))
        red = (side * rng.uniform(0.04, 0.045), rng.uniform(-0.38, -0.37), z)
        blue = (-side * rng.uniform(0.04, 0.045), rng.uniform(-0.38, -0.37), z)
        arm = "left" if side > 0 else "right"  # red on the near side (+x is the left arm's side)
    elif placement == "edge":
        # Rail front ends at the table's front edge; boxes close to the base, between the arms. Rejection sampling
        # in the user's range x [-0.4, 0.4], y [-0.3, 0], kept to what the working arm reaches.
        def draw():
            while True:
                p = (rng.uniform(-0.4, 0.4), rng.uniform(-0.3, 0.0))
                if edge_box_ok(arm, *p):
                    return p
        while True:
            (rx, ry), (bx, by) = draw(), draw()
            if 0.07 <= math.hypot(rx - bx, ry - by) <= 0.30:
                break
        red, blue = (rx, ry, z), (bx, by, z)
        # Reaching across the centre, the arm plane meets an axis-aligned box 30-50 deg off its faces, and
        # the closing fingers push it away (as in the centre layout). Turn each box to the working arm's
        # gripper yaw there (gripper yaw = arm-plane yaw, see SHOULDER_PIVOTS), so the fingers meet faces.
        yaws = {name: edge_box_yaw(arm, *p[:2]) for name, p in (("red", red), ("blue", blue))}
        return {"red": red, "blue": blue, "arm": arm, "placement": placement,
                "robot_table_y": ROBOT_TABLE_Y_EDGE, "yaw": yaws}
    elif placement == "centre_side":
        middle = (rng.uniform(-0.015, 0.015), rng.uniform(-0.39, -0.36), z)
        beside = (x0 + rng.uniform(-0.015, 0.015), rng.uniform(-0.43, -0.39), z)
        red, blue = (middle, beside) if rng.random() < 0.5 else (beside, middle)
    else:
        red = (x0 + rng.uniform(-0.015, 0.015), rng.uniform(-0.37, -0.35), z)
        blue = (x0 + rng.uniform(-0.015, 0.015), rng.uniform(-0.44, -0.42), z)
    return {"red": red, "blue": blue, "arm": arm, "placement": placement}


def base_to_world(p):
    return tuple(a + b for a, b in zip(p, ROBOT_WORLD_POS))


# ----------------------------------------------------------------------------- robot
ARMS = ("left", "right")
ARM_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
# Finger joint targets (rad). left_finger opens negative, right_finger opens positive.
GRIPPER_OPEN = {"left_finger": -0.25, "right_finger": 0.25}  # ~7 cm between finger tips
GRIPPER_CLOSED = {"left_finger": 0.17, "right_finger": -0.17}
# Home: TCP 8 cm above the base plane at y=-0.30 in front of each shoulder, gripper pitched
# 45 deg down (approach = (0, -0.707, -0.707)), fingers closing along world x.
HOME_ARM = {
    "left": (0.0, 0.2281, -1.06, 1.6174, 0.0),
    "right": (0.0, 0.2281, -1.06, 1.6174, 0.0),
}
# Shoulder-pan axis (x, y) in the base frame. A 5-DoF arm's gripper yaw about +z equals the
# azimuth of its TCP around this axis: yaw = atan2(x - xs, -(y - ys)).
SHOULDER_PIVOTS = {"left": (0.17525, -0.0197), "right": (-0.17475, -0.0197)}
JOINT_STIFFNESS = 2000.0  # Nm/rad for the arm drives
JOINT_DAMPING = 60.0
FINGER_STIFFNESS = 60.0
FINGER_DAMPING = 6.0


def joint_names(arm: str) -> list[str]:
    return [f"{arm}_arm_{n}" for n in ARM_JOINTS]


def finger_names(arm: str) -> list[str]:
    return [f"{arm}_arm_left_finger", f"{arm}_arm_right_finger"]


def home_positions() -> dict[str, float]:
    q = {}
    for arm in ARMS:
        q.update(zip(joint_names(arm), HOME_ARM[arm]))
        q[f"{arm}_arm_left_finger"] = GRIPPER_OPEN["left_finger"]
        q[f"{arm}_arm_right_finger"] = GRIPPER_OPEN["right_finger"]
    return q


# ----------------------------------------------------------------------------- cameras
IMAGE_SIZE = 512  # published square RGB
WRIST_FOCAL = 15.0  # USD focal length with 20.955 aperture (~70 deg HFOV)
SCENE_FOCAL = 18.0
# Per-scene override: boxinbox needs the whole table width in view (far tray at |x| ~ 0.43 m).
SCENE_FOCALS = {"stack": SCENE_FOCAL, "boxinbox": 13.0}
APERTURE = 20.955
# Fixed scene camera (base frame): in front of the robot, looking back at the work area.
SCENE_CAMERA_EYE = (0.0, -0.80, 0.38)
SCENE_CAMERA_TARGET = (0.0, -0.30, 0.0)

CAMERAS = {
    # gpt-gear name: (ros sub-namespace, frame id)
    "scene_camera": ("scene_camera", "scene_camera"),
    "left_wrist_camera": ("left_arm", "left_arm_camera_link"),
    "right_wrist_camera": ("right_arm", "right_arm_camera_link"),
}
# Real robot only: cameras read rectified. Their 175 deg wide-angle (fisheye) lenses can't be described by
# the pinhole K that GPT-GEAR uses, so image_proc's rectify node turns <sub>/image_raw + camera_info
# into <sub>/image_rect, whose intrinsics are camera_info.p (first 3x3), not k.
# See "Fisheye lenses" in omniteclab-deployment's omniteclab_ros2_ws/docs/camera-calibration.md.
# The sim's cameras are pinhole and always use image_raw + k.
REAL_RECTIFIED_CAMERAS = ("left_wrist_camera", "right_wrist_camera")


def rectified(camera: str, real: bool) -> bool:
    """True if the adapter reads this camera's image_rect and camera_info.p instead of image_raw and k."""
    return real and camera in REAL_RECTIFIED_CAMERAS

# ----------------------------------------------------------------------------- ROS 2 topics
DEFAULT_NAMESPACE = "omnitec_bot"
NAMESPACE_ENV = "OMNITEC_ROS_NAMESPACE"  # selects which simulation the GPT-GEAR side talks to


# ----------------------------------------------------------------------------- target
# OMNITEC_TARGET=real runs the GPT-GEAR side against the real robot (same ROS topics) instead of
# Isaac Sim: no reset/scene/object_poses topics, the operator places the boxes and judges success.
TARGET_ENV = "OMNITEC_TARGET"
TARGETS = ("sim", "real")
REAL_SCENES = ("stack",)  # scenes supported on the real robot so far


def target() -> str:
    """'sim' (default) or 'real', from $OMNITEC_TARGET."""
    value = (os.environ.get(TARGET_ENV) or "sim").strip().lower()
    if value not in TARGETS:
        raise ValueError(f"${TARGET_ENV} must be one of {TARGETS}, not {value!r}")
    return value


def normalize_namespace(namespace: str | None = None) -> str:
    """'/name' form; None -> $OMNITEC_ROS_NAMESPACE or the default. Nested names like a/b are fine."""
    if namespace is None:
        namespace = os.environ.get(NAMESPACE_ENV) or DEFAULT_NAMESPACE
    namespace = namespace.strip().strip("/")
    if not namespace or not all(part.replace("_", "a").isalnum() and not part[0].isdigit()
                                for part in namespace.split("/")):
        raise ValueError(f"invalid ROS namespace: {namespace!r}")
    return "/" + namespace


def topics(namespace: str | None = None, real: bool = False) -> dict[str, str]:
    """All topic names of one simulation instance (real=True: of the real robot, see rectified())."""
    ns = normalize_namespace(namespace)
    result = {
        "clock": f"{ns}/clock",  # rosgraph_msgs/Clock sim time       (sim -> agent)
        "joint_states": f"{ns}/joint_states",  # sensor_msgs/JointState      (sim -> agent)
        "joint_command": f"{ns}/joint_command",  # sensor_msgs/JointState    (agent -> sim)
        "object_poses": f"{ns}/task/object_poses",  # geometry_msgs/PoseArray [red, blue], base frame
        "reset": f"{ns}/task/reset",  # std_msgs/Int32 seed              (agent -> sim)
        "reset_done": f"{ns}/task/reset_done",  # std_msgs/Int32 seed     (sim -> agent)
        "scene": f"{ns}/task/scene",  # std_msgs/String, latched: scene the sim built (sim -> agent)
        # Real robot only (OMNITEC_TARGET=real; see docs/hardware.md):
        "operator_query": f"{ns}/task/operator_query",  # std_msgs/String JSON, latched (agent -> operator)
        "operator_verdict": f"{ns}/task/operator_verdict",  # std_msgs/String answer (operator -> agent)
    }
    for name, (sub, _frame) in CAMERAS.items():
        result[name + "/image"] = f"{ns}/{sub}/{'image_rect' if rectified(name, real) else 'image_raw'}"
        result[name + "/info"] = f"{ns}/{sub}/camera_info"
    return result


NAMESPACE = normalize_namespace()  # resolved at import from $OMNITEC_ROS_NAMESPACE
TOPICS = topics(NAMESPACE)


def look_at_quat_gl(eye, target, up=(0.0, 0.0, 1.0)):
    """wxyz rotation of a GL/USD camera (-Z forward, +Y up) at ``eye`` looking at ``target``."""
    f = [t - e for t, e in zip(target, eye)]
    n = math.sqrt(sum(v * v for v in f))
    f = [v / n for v in f]
    r = [f[1] * up[2] - f[2] * up[1], f[2] * up[0] - f[0] * up[2], f[0] * up[1] - f[1] * up[0]]
    n = math.sqrt(sum(v * v for v in r))
    r = [v / n for v in r]
    u = [r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]]
    m = [[r[0], u[0], -f[0]], [r[1], u[1], -f[1]], [r[2], u[2], -f[2]]]  # columns: x, y, z axes
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = 2 * math.sqrt(tr + 1)
        q = (0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s)
    else:
        i = max(range(3), key=lambda k: m[k][k])
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * math.sqrt(1 + m[i][i] - m[j][j] - m[k][k])
        q = [0.0] * 4
        q[0] = (m[k][j] - m[j][k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (m[j][i] + m[i][j]) / s
        q[1 + k] = (m[k][i] + m[i][k]) / s
    return tuple(q)


# ----------------------------------------------------------------------------- success rule
def stacked(red, blue, *, xy_tol=0.02, z_tol=0.012) -> bool:
    """Red centre resting one box height above the blue centre, horizontally overlapping."""
    dz = red[2] - blue[2]
    dxy = math.hypot(red[0] - blue[0], red[1] - blue[1])
    blue_on_table = abs(blue[2] - (TABLE_Z_BASE + BOX_SIZE / 2)) < 0.01
    return blue_on_table and dxy < xy_tol and abs(dz - BOX_SIZE) < z_tol


def _quat_rotate_inv(q, v):
    """Rotate vector v by the inverse of unit quaternion q (wxyz)."""
    w, x, y, z = q
    # R^T v for R(q)
    r = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
    return [sum(r[i][j] * v[i] for i in range(3)) for j in range(3)]


def tray_upright(tray_pose, max_tilt_deg: float = 15.0) -> bool:
    """tray_pose: [x, y, z, qw, qx, qy, qz]. True if the tray's up axis is within max_tilt of +z."""
    w, x, y, _z = tray_pose[3:7]
    up_z = 1 - 2 * (x * x + y * y)  # z component of the tray's local +z axis
    return up_z > math.cos(math.radians(max_tilt_deg))


def in_tray(box_pose, tray_pose, *, margin: float = 0.005, max_height: float = 0.041) -> bool:
    """Box centre inside the tray's inner walls and low enough to be resting inside, not on a rim
    or on top of another box. Poses are [x, y, z, qw, qx, qy, qz] in the base frame."""
    local = _quat_rotate_inv(tray_pose[3:7], [b - t for b, t in zip(box_pose[:3], tray_pose[:3])])
    lim = TRAY_INNER_HALF - margin
    return abs(local[0]) < lim and abs(local[1]) < lim and TRAY_FLOOR < local[2] < max_height


def boxes_in_tray(poses: dict) -> bool:
    """boxinbox success geometry: red and green both inside an upright tray."""
    tray = poses["tray"]
    return tray_upright(tray) and in_tray(poses["red"], tray) and in_tray(poses["green"], tray)


def task_success(scene: str, poses: dict) -> bool:
    """Geometric success for a scene (gripper-open requirements are checked by the adapter)."""
    if scene == "stack":
        return stacked(poses["red"][:3], poses["blue"][:3])
    if scene == "boxinbox":
        return boxes_in_tray(poses)
    raise ValueError(f"unknown scene {scene}")
