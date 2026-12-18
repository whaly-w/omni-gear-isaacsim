"""ROS 2 OmniGraph for omnitec-bot (Isaac Sim 6.2, isaacsim.ros2.bridge).

Builds one action graph that, while the timeline is playing, publishes:

    /clock                                  rosgraph_msgs/Clock
    /<ns>/joint_states                      sensor_msgs/JointState
    /<ns>/<camera>/image_raw                sensor_msgs/Image        (rgb8)
    /<ns>/<camera>/camera_info              sensor_msgs/CameraInfo
    /<ns>/<camera>/depth                    sensor_msgs/Image        (32FC1, metres; only with depth=True)

Import and call ``create_ros2_graph`` after the robot and cameras exist on the stage
(the extension ``isaacsim.ros2.bridge`` must be enabled first).
"""

import omni.graph.core as og
import usdrt.Sdf

GRAPH_PATH = "/World/ROS2Graph"


def create_ros2_graph(
    articulation_root: str,
    cameras: dict[str, tuple[str, str]],
    resolution: tuple[int, int] = (480, 640),
    namespace: str = "omnitec_bot",
    graph_path: str = GRAPH_PATH,
    clock_topic: str = "/clock",
    depth: bool = False,
) -> og.Graph:
    """Create the ROS 2 publishing graph.

    Args:
        articulation_root: Prim with PhysicsArticulationRootAPI (joint states are read from it).
        cameras: ``{name: (camera_prim_path, frame_id)}``; topics go under ``/<namespace>/<name>/``.
        resolution: ``(height, width)`` of the published images.
        namespace: ROS node namespace for all robot topics ("" for none).
        graph_path: Where the OmniGraph is created on the stage.
        clock_topic: Sim-time clock topic (use a namespaced one when running several sims).
        depth: Also publish each camera's depth (distance to the image plane, 32FC1 metres) on
            ``<name>/depth``, from the same render product as the RGB image. Off by default.
    """
    keys = og.Controller.Keys
    height, width = resolution

    nodes = [
        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
        ("Context", "isaacsim.ros2.bridge.ROS2Context"),
        ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ("ReadJointState", "isaacsim.sensors.physics.IsaacReadJointState"),
        ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
    ]
    connect = [
        # clock
        ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
        ("Context.outputs:context", "PublishClock.inputs:context"),
        ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
        # joint states
        ("OnPlaybackTick.outputs:tick", "ReadJointState.inputs:execIn"),
        ("ReadJointState.outputs:execOut", "PublishJointState.inputs:execIn"),
        ("Context.outputs:context", "PublishJointState.inputs:context"),
    ]
    for field in (
        "jointNames",
        "jointPositions",
        "jointVelocities",
        "jointEfforts",
        "jointDofTypes",
        "stageMetersPerUnit",
        "sensorTime",
    ):
        connect.append((f"ReadJointState.outputs:{field}", f"PublishJointState.inputs:{field}"))

    values = [
        ("PublishClock.inputs:topicName", clock_topic),
        ("ReadJointState.inputs:prim", [usdrt.Sdf.Path(articulation_root)]),
        ("PublishJointState.inputs:topicName", "joint_states"),
        ("PublishJointState.inputs:nodeNamespace", namespace),
    ]

    for name, (camera_path, frame_id) in cameras.items():
        rp, rgb, info = f"{name}_RenderProduct", f"{name}_PublishRgb", f"{name}_PublishCameraInfo"
        nodes += [
            (rp, "isaacsim.core.nodes.IsaacCreateRenderProduct"),
            (rgb, "isaacsim.ros2.bridge.ROS2CameraHelper"),
            (info, "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
        ]
        connect += [
            ("OnPlaybackTick.outputs:tick", f"{rp}.inputs:execIn"),
            (f"{rp}.outputs:execOut", f"{rgb}.inputs:execIn"),
            (f"{rp}.outputs:execOut", f"{info}.inputs:execIn"),
            (f"{rp}.outputs:renderProductPath", f"{rgb}.inputs:renderProductPath"),
            (f"{rp}.outputs:renderProductPath", f"{info}.inputs:renderProductPath"),
            ("Context.outputs:context", f"{rgb}.inputs:context"),
            ("Context.outputs:context", f"{info}.inputs:context"),
        ]
        values += [
            (f"{rp}.inputs:cameraPrim", [usdrt.Sdf.Path(camera_path)]),
            (f"{rp}.inputs:width", width),
            (f"{rp}.inputs:height", height),
            (f"{rgb}.inputs:type", "rgb"),
            (f"{rgb}.inputs:topicName", f"{name}/image_raw"),
            (f"{rgb}.inputs:frameId", frame_id),
            (f"{rgb}.inputs:nodeNamespace", namespace),
            (f"{info}.inputs:topicName", f"{name}/camera_info"),
            (f"{info}.inputs:frameId", frame_id),
            (f"{info}.inputs:nodeNamespace", namespace),
        ]
        if depth:
            dep = f"{name}_PublishDepth"
            nodes.append((dep, "isaacsim.ros2.bridge.ROS2CameraHelper"))
            connect += [
                (f"{rp}.outputs:execOut", f"{dep}.inputs:execIn"),
                (f"{rp}.outputs:renderProductPath", f"{dep}.inputs:renderProductPath"),
                ("Context.outputs:context", f"{dep}.inputs:context"),
            ]
            values += [
                (f"{dep}.inputs:type", "depth"),
                (f"{dep}.inputs:topicName", f"{name}/depth"),
                (f"{dep}.inputs:frameId", frame_id),
                (f"{dep}.inputs:nodeNamespace", namespace),
            ]

    graph, _, _, _ = og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {keys.CREATE_NODES: nodes, keys.CONNECT: connect, keys.SET_VALUES: values},
    )
    return graph
