"""GPT-GEAR backend for the Isaac Sim omnitec-bot environment; standard library only.

The simulation process GPT-GEAR launches is a *ROS 2 client* (system Python + rclpy):
it never imports Isaac Sim. Isaac Sim runs separately (scripts/omnitec_stack_env.py)
and the two sides only exchange ROS 2 topics.
"""
import hashlib
import os
import subprocess
from pathlib import Path

from environments.benchmarks import validate_task
from environments.common import launch_spec, process_environment

WORKSPACE = Path(__file__).resolve().parents[1]
ROS_DISTRO = os.environ.get("ROS_DISTRO") or "jazzy"
ROS_SETUP = Path(f"/opt/ros/{ROS_DISTRO}/setup.bash")
_ROS_KEYS = ("PATH", "PYTHONPATH", "LD_LIBRARY_PATH", "AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH",
             "ROS_DISTRO", "ROS_VERSION", "ROS_PYTHON_VERSION", "ROS_AUTOMATIC_DISCOVERY_RANGE")


def ros_environment():
    """Environment variables exported by the system ROS 2 setup script."""
    if not ROS_SETUP.is_file():
        raise ValueError(f"ROS 2 setup script not found: {ROS_SETUP} (set ROS_DISTRO)")
    out = subprocess.run(["bash", "-c", f'source "{ROS_SETUP}" >/dev/null 2>&1 && env -0'],
                         capture_output=True, check=True, timeout=30).stdout.decode()
    env = dict(item.split("=", 1) for item in out.split("\0") if "=" in item)
    return {k: env[k] for k in _ROS_KEYS if k in env}


class Backend:
    name = "isaacsim-omnitec"
    dependencies = ("numpy", "scipy", "pillow")
    launch_spec = launch_spec

    def resolve_task(self, args):
        validate_task(self.name, args.task)
        return dict(task=args.task, seed=args.seed)

    def module_roots(self, args):
        return [("gptgear_isaacsim.native", args.env_root), ("gptgear_isaacsim.layout", args.env_root)]

    def preflight(self, args):
        root = Path(args.env_root)
        required = ("gptgear_isaacsim/native.py", "gptgear_isaacsim/layout.py", "gptgear_isaacsim/kinematics.py",
                    "scripts/omnitec_stack_env.py",
                    "omnitec-robot-urdf/omnitec-bot-description/omnitec-bot-description.urdf")
        if root.resolve() != WORKSPACE:
            raise ValueError(f"--env-root must be the GPT-Gear-IsaacSim workspace: {WORKSPACE}")
        ns = os.environ.get("OMNITEC_ROS_NAMESPACE") or "omnitec_bot"
        host = dict(root=str(root), source_sha256={}, transport="ros2", ros_distro=ROS_DISTRO,
                    ros_namespace="/" + ns.strip("/"), target=os.environ.get("OMNITEC_TARGET") or "sim")
        for name in required:
            path = root / name
            if not path.is_file():
                raise ValueError(f"missing environment file: {path}")
            host["source_sha256"][name] = hashlib.sha256(path.read_bytes()).hexdigest()
        if not ROS_SETUP.is_file():
            raise ValueError(f"ROS 2 not found at {ROS_SETUP}")
        host["identity"] = self.resolve_task(args)
        return host

    def environment(self, args):
        env = process_environment(args)  # PYTHONPATH = GPT-GEAR src + env_root
        ros = ros_environment()
        ours = env["PYTHONPATH"]
        env.update(ros)
        env["PYTHONPATH"] = os.pathsep.join(p for p in (ours, ros.get("PYTHONPATH", "")) if p)
        env.setdefault("ROS_DOMAIN_ID", os.environ.get("ROS_DOMAIN_ID", "0"))
        return env
