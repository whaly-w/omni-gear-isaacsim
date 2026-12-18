"""Convert the omnitec-bot URDF to USD (Isaac Sim 6.2 URDF importer).

Run with Isaac Sim's python:
    $ISAAC_SIM_DIR/python.sh scripts/convert_omnitec_bot.py
"""

import argparse
import os

from isaacsim import SimulationApp

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_URDF = os.path.join(WS, "omnitec-robot-urdf", "omnitec-bot-description", "omnitec-bot-description.urdf")
DEFAULT_OUT = os.path.join(WS, "assets", "omnitec_bot")

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--urdf", default=DEFAULT_URDF)
parser.add_argument("--out", default=DEFAULT_OUT, help="Output directory for the USD asset")
parser.add_argument("--stiffness", type=float, default=50.0, help="Joint drive stiffness [Nm/rad]")
parser.add_argument("--damping", type=float, default=2.0, help="Joint drive damping [Nm*s/rad]")
args, _ = parser.parse_known_args()

simulation_app = SimulationApp({"headless": True})

import omni.kit.app

ext_manager = omni.kit.app.get_app().get_extension_manager()
for ext in ("omni.scene.optimizer.core", "isaacsim.robot.schema"):
    ext_manager.set_extension_enabled_immediate(ext, True)

from isaacsim.asset.importer.urdf.impl import URDFImporter, URDFImporterConfig

os.makedirs(args.out, exist_ok=True)
config = URDFImporterConfig(
    urdf_path=args.urdf,
    usd_path=args.out,
    # Keep fixed joints so left_arm_camera_link / right_arm_camera_link stay as prims we can mount cameras on.
    merge_fixed_joints=False,
    fix_base=True,  # robot is bolted to the table
    collision_from_visuals=False,  # URDF already provides collision meshes
    allow_self_collision=False,
    joint_drive_type="force",
    joint_target_type="position",
    override_joint_stiffness=args.stiffness,
    override_joint_damping=args.damping,
    robot_type="Manipulator",
)
usd_path = URDFImporter(config).import_urdf()
print(f"[convert_omnitec_bot] wrote: {usd_path}")

simulation_app.close()
