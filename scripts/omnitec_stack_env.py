"""Isaac Sim 6.2 side of the GPT-GEAR omnitec-bot environment.

Scenes (--scene, see gptgear_isaacsim/layout.py SCENES):
  stack     red + blue 4 cm boxes          (tasks gptgear_stackbox, gptgear_stackbox_twohand)
  boxinbox  red + green 4 cm boxes + tray  (task gptgear_boxinbox)

Everything crosses the boundary as ROS 2 topics (namespace --namespace, default /omnitec_bot, see
gptgear_isaacsim/layout.py):

  published   joint_states, {scene_camera,left_arm,right_arm}/{image_raw,camera_info}, /clock
              task/object_poses  (geometry_msgs/PoseArray, objects in SCENES order, base_link; scoring only)
              task/scene         (std_msgs/String, latched: which scene this sim built)
              task/reset_done    (std_msgs/Int32: seed of the finished reset)
              {scene_camera,left_arm,right_arm}/depth  (sensor_msgs/Image 32FC1 metres; only with --depth)
  subscribed  joint_command      (sensor_msgs/JointState, position targets by joint name)
              task/reset         (std_msgs/Int32: seed -> new object layout, robot back home)

Run:
    $ISAAC_SIM_DIR/python.sh scripts/omnitec_stack_env.py [--scene stack|boxinbox] [--headless] [--seed 0] [--depth]
"""

import argparse
import os
import sys

from isaacsim import SimulationApp

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, WS)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gptgear_isaacsim import layout as L  # noqa: E402  (pure python, no Isaac deps)

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--headless", action="store_true")
parser.add_argument("--seed", type=int, default=0, help="Initial box layout")
parser.add_argument("--scene", choices=sorted(L.SCENES), default=L.DEFAULT_SCENE,
                    help="Objects to build: stack (red+blue boxes) or boxinbox (red+green boxes and a tray)")
parser.add_argument("--physics-hz", type=float, default=120.0)
parser.add_argument("--namespace", default=None,
                    help="ROS namespace for every topic of this sim (default: $OMNITEC_ROS_NAMESPACE or "
                         f"{L.DEFAULT_NAMESPACE}). Use different ones to run several sims side by side.")
parser.add_argument("--save-usd", default="", help="Optionally export the built stage")
parser.add_argument("--depth", action="store_true",
                    help="Also publish each camera's depth image on <camera>/depth (32FC1 metres). Off by default; "
                         "GPT-GEAR does not use it.")
args, _ = parser.parse_known_args()
NS = L.normalize_namespace(args.namespace)
TOPICS = L.topics(NS)

if not L.ROBOT_USD.is_file():
    sys.exit(f"Robot USD not found: {L.ROBOT_USD}\nRun scripts/convert_omnitec_bot.py first.")

simulation_app = SimulationApp({"headless": args.headless})

import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402

app_utils.enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import Pose, PoseArray  # noqa: E402
from isaacsim.core.experimental.objects import GroundPlane  # noqa: E402
from isaacsim.core.experimental.prims import Articulation, RigidPrim  # noqa: E402
from isaacsim.sensors.experimental.rtx import RtxCamera  # noqa: E402
from omnitec_ros2_graph import create_ros2_graph  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import Int32, String  # noqa: E402

# ----------------------------------------------------------------------------- stage
stage_utils.create_new_stage()
stage_utils.set_stage_up_axis("Z")
stage_utils.set_stage_units(meters_per_unit=1.0)
stage = stage_utils.get_current_stage(backend="usd")
UsdGeom.Xform.Define(stage, "/World")
stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))

scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
physx_scene.CreateTimeStepsPerSecondAttr(int(args.physics_hz))

GroundPlane("/World/GroundPlane")
UsdLux.DomeLight.Define(stage, "/World/Lights/Dome").CreateIntensityAttr(800.0)
sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
sun.CreateIntensityAttr(2500.0)
sun.CreateAngleAttr(1.0)
UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-40.0, 25.0, 0.0))


def visual_material(path, rgb, roughness=0.6):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def physics_material(path, static, dynamic):
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(static)
    api.CreateDynamicFrictionAttr(dynamic)
    api.CreateRestitutionAttr(0.0)
    return mat


def add_box(path, size, pos, material, physics_mat=None):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube)
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    xf.AddOrientOp().Set(Gf.Quatf(1, 0, 0, 0))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    binding = UsdShade.MaterialBindingAPI.Apply(cube.GetPrim())
    binding.Bind(material)
    if physics_mat is not None:
        binding.Bind(physics_mat, UsdShade.Tokens.weakerThanDescendants, "physics")
    return cube


# Table (static)
wood = visual_material("/World/Looks/Wood", (0.55, 0.38, 0.22))
metal = visual_material("/World/Looks/Metal", (0.25, 0.25, 0.27), 0.3)
table_phys = physics_material("/World/PhysicsMaterials/Table", 0.8, 0.6)
sx, sy = L.TABLE_SIZE
# Parent xform: the 'edge' layouts move the table (not the fixed-base robot) so the robot sits at its back edge.
table_xf = UsdGeom.Xform.Define(stage, "/World/Table")
table_translate = UsdGeom.Xformable(table_xf).AddTranslateOp()
add_box("/World/Table/Top", (sx, sy, 0.04), (0, 0, L.TABLE_HEIGHT - 0.02), wood, table_phys)
leg_h = L.TABLE_HEIGHT - 0.04
for i, (lx, ly) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
    add_box(f"/World/Table/Leg{i}", (0.05, 0.05, leg_h), (lx * (sx / 2 - 0.05), ly * (sy / 2 - 0.05), leg_h / 2), metal)

# Dynamic objects of the selected scene
box_phys = physics_material("/World/PhysicsMaterials/Box", *L.BOX_FRICTION)
layout = L.sample_layout(args.seed, args.scene)
table_translate.Set(Gf.Vec3d(*L.table_world_xy(layout), 0.0))
OBJECTS = L.SCENES[args.scene]
OBJECT_PATHS = {}


def solver_settings(prim):
    rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    rb.CreateSolverPositionIterationCountAttr(16)
    rb.CreateSolverVelocityIterationCountAttr(4)


def add_small_box(color):
    path = f"/World/{color.capitalize()}Box"
    cube = add_box(path, (L.BOX_SIZE,) * 3, L.base_to_world(layout[color]),
                   visual_material(f"/World/Looks/{color}", L.BOX_COLORS[color], 0.4), box_phys)
    UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
    UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(L.BOX_MASS)
    # Torsional patch friction: stops a pinched box from swinging about the finger contact axis.
    col = PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
    col.CreateTorsionalPatchRadiusAttr(0.015)
    col.CreateMinTorsionalPatchRadiusAttr(0.008)
    solver_settings(cube.GetPrim())
    return path


def add_tray():
    """Open-top tray: one rigid body (origin = bottom centre) with a floor and four wall colliders."""
    path = "/World/Tray"
    xf = UsdGeom.Xform.Define(stage, path)
    ops = UsdGeom.Xformable(xf)
    ops.AddTranslateOp().Set(Gf.Vec3d(*L.base_to_world(layout["tray"])))
    ops.AddOrientOp().Set(Gf.Quatf(1, 0, 0, 0))
    UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
    UsdPhysics.MassAPI.Apply(xf.GetPrim()).CreateMassAttr(L.TRAY_MASS)
    solver_settings(xf.GetPrim())
    look = visual_material("/World/Looks/tray", L.BOX_COLORS["tray"], 0.5)
    phys = physics_material("/World/PhysicsMaterials/Tray", *L.TRAY_FRICTION)
    o, w, f, h = L.TRAY_OUTER, L.TRAY_WALL, L.TRAY_FLOOR, L.TRAY_HEIGHT
    parts = {"Floor": ((o, o, f), (0, 0, f / 2)),
             "WallXp": ((w, o, h), (o / 2 - w / 2, 0, h / 2)), "WallXn": ((w, o, h), (-o / 2 + w / 2, 0, h / 2)),
             "WallYp": ((o - 2 * w, w, h), (0, o / 2 - w / 2, h / 2)),
             "WallYn": ((o - 2 * w, w, h), (0, -o / 2 + w / 2, h / 2))}
    for name, (size, pos) in parts.items():
        add_box(f"{path}/{name}", size, pos, look, phys)
    return path


for name in OBJECTS:
    OBJECT_PATHS[name] = add_tray() if name == "tray" else add_small_box(name)

# Robot (fixed base, PhysX variant)
robot_prim = stage_utils.add_reference_to_stage(str(L.ROBOT_USD), "/World/omnitec_bot", variants=[("Physics", "physx")])
UsdGeom.Xformable(robot_prim).ClearXformOpOrder()
UsdGeom.Xformable(robot_prim).AddTranslateOp().Set(Gf.Vec3d(*L.ROBOT_WORLD_POS))
articulation_root = next(str(p.GetPath()) for p in stage.Traverse()
                         if p.HasAPI(UsdPhysics.ArticulationRootAPI) and str(p.GetPath()).startswith("/World/omnitec_bot"))


def set_lens(path, focal):
    cam = UsdGeom.Camera(stage.GetPrimAtPath(path))
    cam.GetFocalLengthAttr().Set(focal)
    cam.GetHorizontalApertureAttr().Set(L.APERTURE)
    cam.GetVerticalApertureAttr().Set(L.APERTURE)  # square images
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.01, 100.0))


# Cameras: wrist cameras on the camera links (lens looks along link +Z), fixed scene camera.
ros_cameras = {}
for arm in L.ARMS:
    link = next(str(p.GetPath()) for p in stage.Traverse() if p.GetName() == f"{arm}_arm_camera_link")
    cam = RtxCamera(f"{link}/camera", translations=np.array([0.0, 0.0, 0.001]),
                    orientations=np.array([0.0, 1.0, 0.0, 0.0]))
    set_lens(cam.paths[0], L.WRIST_FOCAL)
    ros_cameras[f"{arm}_arm"] = (cam.paths[0], f"{arm}_arm_camera_link")
q = L.look_at_quat_gl(L.SCENE_CAMERA_EYE, L.SCENE_CAMERA_TARGET)
scene_cam = RtxCamera("/World/SceneCamera", translations=np.array(L.base_to_world(L.SCENE_CAMERA_EYE)),
                      orientations=np.array(q))
set_lens(scene_cam.paths[0], L.SCENE_FOCALS[args.scene])
ros_cameras["scene_camera"] = (scene_cam.paths[0], "scene_camera")

create_ros2_graph(articulation_root, ros_cameras, (L.IMAGE_SIZE, L.IMAGE_SIZE), namespace=NS.strip("/"),
                  clock_topic=TOPICS["clock"], depth=args.depth)

if args.save_usd:
    stage.Export(args.save_usd)

# ----------------------------------------------------------------------------- run
timeline = omni.timeline.get_timeline_interface()
timeline.play()
for _ in range(5):
    simulation_app.update()

robot = Articulation(articulation_root)
objects = RigidPrim([OBJECT_PATHS[name] for name in OBJECTS])
dof_names = list(robot.dof_names)
dof_index = {n: i for i, n in enumerate(dof_names)}
finger = np.array(["finger" in n for n in dof_names])
robot.set_dof_gains(stiffnesses=np.where(finger, L.FINGER_STIFFNESS, L.JOINT_STIFFNESS)[None],
                    dampings=np.where(finger, L.FINGER_DAMPING, L.JOINT_DAMPING)[None])
HOME = np.array([L.home_positions()[n] for n in dof_names])[None]


def apply_reset(seed):
    lay = L.sample_layout(seed, args.scene)
    n = len(OBJECTS)
    pos = np.array([L.base_to_world(lay[name]) for name in OBJECTS])
    objects.set_world_poses(positions=pos, orientations=np.array([L.object_quat(lay, name) for name in OBJECTS]))
    objects.set_velocities(np.zeros((n, 3)), np.zeros((n, 3)))
    table_translate.Set(Gf.Vec3d(*L.table_world_xy(lay), 0.0))
    robot.set_dof_positions(HOME)
    robot.set_dof_velocities(np.zeros_like(HOME))
    robot.set_dof_position_targets(HOME)
    where = " ".join(f"{name}={np.round(lay[name], 3)}" for name in OBJECTS)
    extra = f" tray={lay['tray_placement']}" if "tray_placement" in lay else f" boxes={lay.get('placement')} robot_table_y={L.robot_table_y(lay):.2f}"
    print(f"[stack_env] reset scene={args.scene} seed={seed} arm={lay['arm']}{extra} {where}", flush=True)


rclpy.init()
node = rclpy.create_node("omnitec_stack_env", namespace=NS)
state = {"command": None, "reset": None, "reset_wait": 0, "reset_seed": None}
node.create_subscription(JointState, TOPICS["joint_command"], lambda m: state.__setitem__("command", m), 10)
node.create_subscription(Int32, TOPICS["reset"], lambda m: state.__setitem__("reset", int(m.data)), 10)
pose_pub = node.create_publisher(PoseArray, TOPICS["object_poses"], 10)
done_pub = node.create_publisher(Int32, TOPICS["reset_done"], 10)
scene_pub = node.create_publisher(String, TOPICS["scene"], QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
scene_pub.publish(String(data=args.scene))  # latched: late joiners still learn which scene this is

apply_reset(args.seed)
print(f"[stack_env] ready: scene {args.scene}, {len(dof_names)} dofs, topics under {NS}", flush=True)

world_origin = np.array(L.ROBOT_WORLD_POS)
while simulation_app.is_running():
    simulation_app.update()
    rclpy.spin_once(node, timeout_sec=0.0)
    if state["reset"] is not None and state["reset_wait"] > 0 and state["reset"] == state["reset_seed"]:
        state["reset"] = None  # resend of the reset already settling: do not restart it
    if state["reset"] is not None:
        state["reset_seed"], state["reset"] = state["reset"], None
        state["command"] = None  # drop stale targets
        apply_reset(state["reset_seed"])
        state["reset_wait"] = 30  # let boxes settle before acknowledging
    elif state["command"] is not None:
        msg, state["command"] = state["command"], None
        targets = robot.get_dof_position_targets().numpy().copy()
        for name, value in zip(msg.name, msg.position):
            if name in dof_index:
                targets[0, dof_index[name]] = value
        robot.set_dof_position_targets(targets)
    if state["reset_wait"] > 0:
        state["reset_wait"] -= 1
        if state["reset_wait"] == 0:
            done_pub.publish(Int32(data=state["reset_seed"]))
    positions, orientations = objects.get_world_poses()
    positions, orientations = positions.numpy(), orientations.numpy()
    msg = PoseArray()
    msg.header.frame_id = "base_link"
    msg.header.stamp = node.get_clock().now().to_msg()
    for p, o in zip(positions - world_origin, orientations):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = map(float, p)
        pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = map(float, o)
        msg.poses.append(pose)
    pose_pub.publish(msg)

node.destroy_node()
rclpy.shutdown()
timeline.stop()
simulation_app.close()
