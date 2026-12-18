"""Isaac Sim 6.2 scene: omnitec-bot mounted on a table, a box in front of it,
and an RTX camera on each arm's camera_link.

Run (GUI):
    $ISAAC_SIM_DIR/python.sh scripts/omnitec_table_scene.py

Headless check (renders N frames, saves PNGs from every camera, exits):
    $ISAAC_SIM_DIR/python.sh scripts/omnitec_table_scene.py --headless --capture 120

ROS 2 (on by default, --no-ros to disable) publishes while playing:
    /clock, /omnitec_bot/joint_states,
    /omnitec_bot/{left_arm,right_arm}/image_raw, /omnitec_bot/{left_arm,right_arm}/camera_info

Requires the converted robot USD (run scripts/convert_omnitec_bot.py first).
"""

import argparse
import os
import sys

from isaacsim import SimulationApp

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_ROBOT_USD = os.path.join(WS, "assets", "omnitec_bot", "omnitec-bot-description", "omnitec-bot-description.usda")

parser = argparse.ArgumentParser(description="omnitec-bot table scene")
parser.add_argument("--robot-usd", default=DEFAULT_ROBOT_USD)
parser.add_argument("--headless", action="store_true")
parser.add_argument("--capture", type=int, default=0, help="Run N frames, save camera PNGs, then exit")
parser.add_argument("--out-dir", default=os.path.join(WS, "output"))
parser.add_argument("--save-usd", default=os.path.join(WS, "scenes", "omnitec_table_scene.usda"))
parser.add_argument("--no-ros", action="store_true", help="Do not create the ROS 2 graph")
parser.add_argument("--ros-namespace", default="omnitec_bot")
parser.add_argument("--resolution", type=int, nargs=2, default=[480, 640], metavar=("H", "W"))
args, _ = parser.parse_known_args()

if not os.path.isfile(args.robot_usd):
    sys.exit(f"Robot USD not found: {args.robot_usd}\nRun scripts/convert_omnitec_bot.py first.")

simulation_app = SimulationApp({"headless": args.headless})

if not args.no_ros:
    import isaacsim.core.experimental.utils.app as app_utils

    app_utils.enable_extension("isaacsim.ros2.bridge")
    simulation_app.update()

import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.timeline
from isaacsim.core.experimental.objects import GroundPlane
from isaacsim.core.experimental.prims import RigidPrim
from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade

# ----------------------------------------------------------------------------
# Scene layout (metres, Z-up). The robot faces -Y.
# ----------------------------------------------------------------------------
TABLE_SIZE = (1.2, 0.8)  # x, y
TABLE_HEIGHT = 0.75  # top surface height
TABLE_TOP_THICKNESS = 0.04
TABLE_POS = (0.0, 0.0)

ROBOT_POS = (0.0, 0.2, TABLE_HEIGHT + 0.01)  # base mesh bottom sits at z=-0.01 in robot frame
BOX_SIZE = 0.05
BOX_POS = (0.0, -0.18, TABLE_HEIGHT + BOX_SIZE / 2)
BOX_MASS = 0.1

CAMERA_LINKS = ("left_arm_camera_link", "right_arm_camera_link")
# camera_link mesh is a thin plate behind its +Z face, so the lens looks along link +Z.
# USD cameras look down -Z, so flip 180 deg about X (wxyz).
CAMERA_IN_LINK_QUAT = (0.0, 1.0, 0.0, 0.0)
CAMERA_FOCAL_LENGTH = 15.0  # with default 20.955 aperture -> ~70 deg horizontal FOV (typical wrist cam)

stage_utils.create_new_stage()
stage_utils.set_stage_up_axis("Z")
stage_utils.set_stage_units(meters_per_unit=1.0)
stage = stage_utils.get_current_stage(backend="usd")
UsdGeom.Xform.Define(stage, "/World")
stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))

# Physics scene
physics_scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
physics_scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
physics_scene.CreateGravityMagnitudeAttr(9.81)

# Ground + lights
GroundPlane("/World/GroundPlane")
dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
dome.CreateIntensityAttr(800.0)
sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
sun.CreateIntensityAttr(2500.0)
sun.CreateAngleAttr(1.0)
UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-40.0, 25.0, 0.0))


def make_material(path: str, rgb: tuple[float, float, float], roughness: float = 0.6) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def set_lens(cam: RtxCamera, focal_length: float, h_aperture: float = 20.955) -> None:
    """Author focalLength / horizontalAperture directly on the USD camera (same units, so FOV = 2*atan(ha/2f)).

    Note: Camera.set_focal_lengths() in Isaac Sim 6.2 scales its input by 10, so we avoid it.
    """
    usd_cam = UsdGeom.Camera(stage.GetPrimAtPath(cam.paths[0]))
    usd_cam.GetFocalLengthAttr().Set(focal_length)
    usd_cam.GetHorizontalApertureAttr().Set(h_aperture)


def add_box(path: str, size: tuple[float, float, float], pos: tuple[float, float, float], material) -> UsdGeom.Cube:
    """Axis-aligned box (unit cube scaled) with a static collider."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube)
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)
    return cube


# ----------------------------------------------------------------------------
# Table (static): top + 4 legs
# ----------------------------------------------------------------------------
wood = make_material("/World/Looks/Wood", (0.55, 0.38, 0.22))
metal = make_material("/World/Looks/Metal", (0.25, 0.25, 0.27), roughness=0.3)
UsdGeom.Xform.Define(stage, "/World/Table")
tx, ty = TABLE_POS
sx, sy = TABLE_SIZE
add_box("/World/Table/Top", (sx, sy, TABLE_TOP_THICKNESS), (tx, ty, TABLE_HEIGHT - TABLE_TOP_THICKNESS / 2), wood)
leg_h = TABLE_HEIGHT - TABLE_TOP_THICKNESS
for i, (lx, ly) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
    add_box(
        f"/World/Table/Leg{i}",
        (0.05, 0.05, leg_h),
        (tx + lx * (sx / 2 - 0.05), ty + ly * (sy / 2 - 0.05), leg_h / 2),
        metal,
    )

# ----------------------------------------------------------------------------
# Box (dynamic rigid body) in front of the robot
# ----------------------------------------------------------------------------
box_mat = make_material("/World/Looks/BoxBlue", (0.1, 0.35, 0.85))
box = add_box("/World/Box", (BOX_SIZE,) * 3, BOX_POS, box_mat)
UsdPhysics.RigidBodyAPI.Apply(box.GetPrim())
UsdPhysics.MassAPI.Apply(box.GetPrim()).CreateMassAttr(BOX_MASS)

# ----------------------------------------------------------------------------
# Robot (fixed base, PhysX physics variant)
# ----------------------------------------------------------------------------
robot_prim = stage_utils.add_reference_to_stage(
    args.robot_usd, "/World/omnitec_bot", variants=[("Physics", "physx")]
)
UsdGeom.Xformable(robot_prim).ClearXformOpOrder()
UsdGeom.Xformable(robot_prim).AddTranslateOp().Set(Gf.Vec3d(*ROBOT_POS))

# ----------------------------------------------------------------------------
# Cameras on the camera links
# ----------------------------------------------------------------------------
link_paths = {}
for prim in stage.Traverse():
    if prim.GetName() in CAMERA_LINKS and str(prim.GetPath()).startswith("/World/omnitec_bot"):
        link_paths[prim.GetName()] = str(prim.GetPath())
missing = set(CAMERA_LINKS) - set(link_paths)
if missing:
    sys.exit(f"Camera link(s) not found in robot USD: {sorted(missing)}")

cameras = {}
for link_name, link_path in link_paths.items():
    cam = RtxCamera(
        f"{link_path}/camera",
        tick_rate=30.0,
        translations=np.array([0.0, 0.0, 0.001]),
        orientations=np.array(CAMERA_IN_LINK_QUAT),
    )
    set_lens(cam, CAMERA_FOCAL_LENGTH)
    cam.camera.set_clipping_ranges(0.01, 100.0)
    cameras[link_name.replace("_camera_link", "")] = cam
    print(f"[scene] camera attached: {cam.paths[0]}")

# Overview camera (for checking the scene; not part of the robot)
eye, target = Gf.Vec3d(1.3, -1.3, 1.45), Gf.Vec3d(0.0, 0.05, 0.85)
look = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse()
q = look.ExtractRotationQuat()
overview = RtxCamera(
    "/World/OverviewCamera",
    translations=np.array([eye[0], eye[1], eye[2]]),
    orientations=np.array([q.GetReal(), *q.GetImaginary()]),
)
set_lens(overview, 24.0)
cameras["overview"] = overview

# ----------------------------------------------------------------------------
# ROS 2 graph: joint states + wrist camera images / camera_info + clock
# ----------------------------------------------------------------------------
if not args.no_ros:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from omnitec_ros2_graph import create_ros2_graph

    articulation_root = next(
        str(p.GetPath())
        for p in stage.Traverse()
        if p.HasAPI(UsdPhysics.ArticulationRootAPI) and str(p.GetPath()).startswith("/World/omnitec_bot")
    )
    ros_cameras = {
        name: (cameras[name].paths[0], f"{name}_camera_link") for name in ("left_arm", "right_arm")
    }
    create_ros2_graph(articulation_root, ros_cameras, tuple(args.resolution), namespace=args.ros_namespace)
    print(f"[scene] ROS 2 graph created (articulation root: {articulation_root})")

if args.save_usd:
    os.makedirs(os.path.dirname(args.save_usd), exist_ok=True)
    stage.Export(args.save_usd)
    print(f"[scene] saved stage: {args.save_usd}")

# ----------------------------------------------------------------------------
# Run
# ----------------------------------------------------------------------------
sensors = {}
if args.capture:
    H, W = args.resolution
    for name, cam in cameras.items():
        sensors[name] = CameraSensor(cam, resolution=(H, W), annotators=["rgb"])

timeline = omni.timeline.get_timeline_interface()
timeline.play()

frame = 0
while simulation_app.is_running():
    simulation_app.update()
    frame += 1
    if args.capture and frame >= args.capture:
        from PIL import Image

        os.makedirs(args.out_dir, exist_ok=True)
        for name, sensor in sensors.items():
            data, _ = sensor.get_data("rgb")
            if data is None:
                print(f"[scene] WARNING: no rgb data from {name}")
                continue
            img = data.numpy()[..., :3].astype(np.uint8)
            path = os.path.join(args.out_dir, f"{name}_rgb.png")
            Image.fromarray(img).save(path)
            print(f"[scene] {name}: saved {path} (mean={img.mean():.1f})")
        box_z = RigidPrim("/World/Box").get_world_poses()[0].numpy()[0, 2]
        print(f"[scene] box world z after {frame} frames: {box_z:.4f} (table top {TABLE_HEIGHT})")
        break

timeline.stop()
simulation_app.close()
