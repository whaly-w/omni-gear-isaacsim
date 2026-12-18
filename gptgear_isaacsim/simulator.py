"""GPT-GEAR simulation entry point for the Isaac Sim omnitec-bot environment (ROS 2 client).

Requires the Isaac Sim side to be running: scripts/omnitec_stack_env.py
"""
from environments.simulator import run


def create_native(args):
    from .native import IsaacOmnitecNative
    return IsaacOmnitecNative(args)


def main(argv=None):
    run("isaacsim-omnitec", create_native, argv=argv)


if __name__ == "__main__":
    main()
