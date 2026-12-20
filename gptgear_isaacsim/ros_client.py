"""ROS 2 client for the Isaac Sim omnitec-bot stacking environment.

The agent side never imports Isaac Sim: it only sees the topics declared in ``layout.TOPICS``.
With ``real=True`` the same client drives the real robot (same topic names): the sim-only topics
(task/reset, task/scene, task/object_poses, clock) are not needed, and the operator topics
(task/operator_query, task/operator_verdict) are used instead; see docs/hardware.md.
rclpy spins in a background thread; public methods are safe to call from the owner thread.
"""
from __future__ import annotations

import json
import threading
import time

import numpy as np

from . import layout as L


class RosEnvClient:
    def __init__(self, node_name: str = "gptgear_omnitec_client", namespace: str | None = None,
                 real: bool = False):
        """namespace: the sim's ROS namespace; None -> $OMNITEC_ROS_NAMESPACE or /omnitec_bot.
        real: talk to the real robot (no sim-only topics; operator topics instead)."""
        import rclpy
        from geometry_msgs.msg import PoseArray
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image, JointState
        from rosgraph_msgs.msg import Clock
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import Int32, String

        self._JointState, self._Int32, self._String = JointState, Int32, String
        self.real = bool(real)
        if not rclpy.ok():
            # No rclpy signal handlers: on SIGINT/SIGTERM they would shut the context down before
            # the GPT-GEAR runner (which owns those signals) can finalize and ask the operator.
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self._owns_rclpy = True
        self.namespace = L.normalize_namespace(namespace)
        self.topics = T = L.topics(self.namespace, real=self.real)
        self.node = rclpy.create_node(node_name, namespace=self.namespace)
        self._lock = threading.Lock()
        self._joint_state = None
        self._joint_stamp = 0.0
        self._images: dict[str, tuple[np.ndarray, float]] = {}
        self._infos: dict[str, np.ndarray] = {}
        self._objects = None
        self._reset_done = None
        self._sim_time = None  # latest <ns>/clock, seconds
        self._scene = None  # scene name the sim announced (latched topic)
        self._verdicts: list[tuple[float, str]] = []  # (monotonic receive time, answer), real robot only
        self._skipped_encodings: dict[str, str] = {}  # camera -> unsupported image encoding received
        self._query_id = 0

        n = self.node
        n.create_subscription(JointState, T["joint_states"], self._on_joints, 10)
        n.create_subscription(PoseArray, T["object_poses"], self._on_objects, 10)
        n.create_subscription(Int32, T["reset_done"], self._on_reset_done, 10)
        n.create_subscription(Clock, T["clock"], self._on_clock, qos_profile_sensor_data)
        n.create_subscription(String, T["scene"], self._on_scene,
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for cam in L.CAMERAS:
            n.create_subscription(Image, T[cam + "/image"],
                                  lambda m, c=cam: self._on_image(c, m), qos_profile_sensor_data)
            n.create_subscription(CameraInfo, T[cam + "/info"],
                                  lambda m, c=cam: self._on_info(c, m), qos_profile_sensor_data)
        self._cmd_pub = n.create_publisher(JointState, T["joint_command"], 10)
        self._reset_pub = n.create_publisher(Int32, T["reset"], 10)
        if self.real:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self._query_pub = n.create_publisher(String, T["operator_query"], latched)
            n.create_subscription(String, T["operator_verdict"], self._on_verdict, 10)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(n)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ callbacks
    def _spin(self):
        while not self._stop.is_set():
            self._executor.spin_once(timeout_sec=0.05)

    def _on_joints(self, m):
        now = time.monotonic()
        with self._lock:
            old, old_stamp = self._joint_state or {}, self._joint_stamp
            state = dict(old)  # merge: a driver may publish the joints in several messages
            for i, (name, pos) in enumerate(zip(m.name, m.position)):
                if len(m.velocity) == len(m.name):
                    vel = m.velocity[i]
                elif name in old and now - old_stamp > 1e-3:  # no velocity published: estimate it
                    vel = (pos - old[name][0]) / (now - old_stamp)
                else:
                    vel = 0.0
                state[name] = (pos, vel)
            self._joint_state = state
            self._joint_stamp = now

    def _on_verdict(self, m):
        with self._lock:
            self._verdicts.append((time.monotonic(), m.data.strip().lower()))
            del self._verdicts[:-50]

    def _on_scene(self, m):
        with self._lock:
            self._scene = m.data

    @property
    def scene(self) -> str | None:
        """Scene the simulation built (gptgear_isaacsim.layout.SCENES key), once announced."""
        with self._lock:
            return self._scene

    def _on_objects(self, m):
        with self._lock:
            self._objects = [np.array([p.position.x, p.position.y, p.position.z,
                                       p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z])
                             for p in m.poses]

    def _on_clock(self, m):
        with self._lock:
            self._sim_time = m.clock.sec + m.clock.nanosec * 1e-9

    def sim_time(self):
        """Simulation time of this sim (from its clock topic), or None before the first message."""
        with self._lock:
            return self._sim_time

    def _on_reset_done(self, m):
        with self._lock:
            self._reset_done = int(m.data)

    def _on_image(self, cam, m):
        if m.encoding not in ("rgb8", "rgba8", "bgr8", "bgra8"):
            with self._lock:
                self._skipped_encodings[cam] = m.encoding
            return
        channels = 4 if m.encoding in ("rgba8", "bgra8") else 3
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // channels, channels)[:, :m.width, :3]
        if m.encoding in ("bgr8", "bgra8"):
            img = img[..., ::-1]
        with self._lock:
            self._images[cam] = (np.ascontiguousarray(img), time.monotonic())

    def _on_info(self, cam, m):
        # A rectified image (image_rect) has no distortion and goes with the projection matrix p;
        # the raw image goes with k.
        if L.rectified(cam, self.real):
            k = np.array(m.p, float).reshape(3, 4)[:, :3]
        else:
            k = np.array(m.k, float).reshape(3, 3)
        with self._lock:
            self._infos[cam] = (k, (m.height, m.width))

    # ------------------------------------------------------------------ queries
    def joint_positions(self) -> dict[str, float]:
        with self._lock:
            if self._joint_state is None:
                raise RuntimeError("no joint_states received")
            return {k: v[0] for k, v in self._joint_state.items()}

    def joint_velocities(self) -> dict[str, float]:
        with self._lock:
            return {k: v[1] for k, v in (self._joint_state or {}).items()}

    def object_poses(self) -> dict[str, np.ndarray] | None:
        """Ground-truth object poses by name (base frame). For success evaluation only, never for the policy."""
        with self._lock:
            names = L.SCENES.get(self._scene or "")
            if self._objects is None or names is None or len(self._objects) != len(names):
                return None
            return {name: pose.copy() for name, pose in zip(names, self._objects)}

    def camera_info(self, cam: str):
        """(3x3 intrinsics, (height, width)) matching this camera's image topic, or None before the first
        camera_info: p's 3x3 part for a rectified camera, else k."""
        with self._lock:
            return self._infos.get(cam)

    def latest_images(self) -> dict[str, tuple[np.ndarray, float]]:
        with self._lock:
            return dict(self._images)

    def fresh_images(self, after: float, timeout: float = 30.0, cameras=None) -> dict[str, np.ndarray]:
        """Wait for one image per camera in ``cameras`` (default: all) received after monotonic time ``after``.
        Other cameras are included with their latest image if they have one."""
        cameras = tuple(cameras or L.CAMERAS)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            imgs = self.latest_images()
            if all(c in imgs and imgs[c][1] > after for c in cameras):
                return {c: imgs[c][0] for c in L.CAMERAS if c in imgs}
            time.sleep(0.01)
        source = "the robot's camera drivers" if self.real else "Isaac Sim (is scripts/omnitec_stack_env.py running?)"
        raise TimeoutError(f"camera images not received from {source}{self._encoding_hint()}")

    def _encoding_hint(self) -> str:
        """Why images may be missing: cameras that only sent encodings the client ignores."""
        with self._lock:
            skipped = {c: e for c, e in self._skipped_encodings.items() if c not in self._images}
        if not skipped:
            return ""
        return ("; ignored images with unsupported encoding (" +
                ", ".join(f"{c}: {e}" for c, e in skipped.items()) +
                "); publish rgb8, bgr8, rgba8 or bgra8, e.g. usb_cam pixel_format:=mjpeg2rgb")

    # ------------------------------------------------------------------ commands
    def wait_ready(self, timeout: float = 60.0, cameras=None):
        """Wait for joint states and every camera in ``cameras`` (default: all); in the sim also for the
        scene and object poses."""
        cameras = tuple(cameras or L.CAMERAS)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                missing = [] if self._joint_state is not None else [self.topics["joint_states"]]
                missing += [self.topics[c + "/image"] for c in cameras if c not in self._images]
                missing += [self.topics[c + "/info"] for c in cameras if c not in self._infos]
                if not self.real:
                    missing += [] if self._objects is not None else [self.topics["object_poses"]]
                    missing += [] if self._scene is not None else [self.topics["scene"]]
            if not missing:
                return
            time.sleep(0.05)
        if self.real:
            raise TimeoutError("real robot topics not available: " + ", ".join(missing) + self._encoding_hint())
        raise TimeoutError("Isaac Sim environment topics not available; start scripts/omnitec_stack_env.py --namespace " + self.namespace)

    # ------------------------------------------------------------------ operator (real robot)
    def ask_operator(self, kind: str, question: str, answers: dict[str, tuple[str, ...]], details=None,
                     timeout: float | None = None) -> str:
        """Publish a query on task/operator_query and wait for an accepted answer on task/operator_verdict.

        answers maps each result to the words that mean it, e.g. {"yes": ("y", "yes"), "no": ("n", "no")}.
        Only answers received after the query are used; unknown words are ignored. "abort" is always accepted.
        """
        accepted = {w: key for key, words in answers.items() for w in words}
        accepted.update(abort="abort")
        with self._lock:
            self._query_id += 1
            query = dict(id=self._query_id, kind=kind, question=question,
                         answers=sorted(accepted), details=details or {}, stamp=time.time())
            asked_at = time.monotonic()
        self._query_pub.publish(self._String(data=json.dumps(query)))
        print(f"[operator] waiting for an answer on {self.topics['operator_verdict']}: {question}", flush=True)
        deadline = None if timeout is None else asked_at + timeout
        while deadline is None or time.monotonic() < deadline:
            with self._lock:
                for t, word in self._verdicts:
                    if t > asked_at and word in accepted:
                        self._verdicts.clear()
                        result = accepted[word]
                        break
                else:
                    result = None
            if result is not None:
                self._query_pub.publish(self._String(data=json.dumps(dict(query, answered=result))))
                return result
            time.sleep(0.05)
        raise TimeoutError(f"no operator answer to {kind!r} within {timeout:g} s")

    def abort_requested(self, since: float) -> bool:
        """True if the operator sent "abort" after monotonic time ``since`` (outside a query)."""
        with self._lock:
            return any(t > since and word == "abort" for t, word in self._verdicts)

    def reset(self, seed: int, timeout: float = 120.0, resend: float = 10.0):
        """Ask the sim for layout ``seed`` and wait for its acknowledgement.

        The sim ignores repeats of a reset it is still settling, so resending only covers lost messages.
        """
        with self._lock:
            self._reset_done = None
        self._reset_pub.publish(self._Int32(data=int(seed)))
        deadline = time.monotonic() + timeout
        next_publish = time.monotonic() + resend
        while time.monotonic() < deadline:
            with self._lock:
                if self._reset_done == int(seed):
                    return
            if time.monotonic() > next_publish:  # tolerate a lost message
                self._reset_pub.publish(self._Int32(data=int(seed)))
                next_publish = time.monotonic() + resend
            time.sleep(0.02)
        raise TimeoutError("environment reset not acknowledged")

    def command(self, targets: dict[str, float]):
        msg = self._JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = list(targets)
        msg.position = [float(v) for v in targets.values()]
        self._cmd_pub.publish(msg)

    def wait_settled(self, targets: dict[str, float], *, tol: float = 0.01, vel_tol: float = 0.05,
                     timeout: float = 4.0, settle_names=None) -> bool:
        """Wait until the commanded joints reach their targets (or stop moving).

        ``timeout`` and the stillness windows are in *simulation* seconds (this sim's clock topic), so a
        sim slowed down by load, e.g. several instances on one machine, still gets the same physics time
        per step. A generous wall-clock cap (20x) guards against a stopped simulation.
        """
        names = list(settle_names or targets)
        now = self.sim_time
        if now() is None:  # no clock yet: fall back to wall time
            now = time.monotonic
        start, wall_cap = now(), time.monotonic() + 20.0 * timeout
        still_since = None
        while now() - start < timeout and time.monotonic() < wall_cap:
            time.sleep(0.02)
            q, dq = self.joint_positions(), self.joint_velocities()
            err = max(abs(q[n] - targets[n]) for n in names if n in targets)
            vel = max(abs(dq.get(n, 0.0)) for n in names)
            if err < tol and vel < vel_tol:
                return True
            if vel < vel_tol and now() - start > 0.3:
                still_since = still_since or now()
                if now() - still_since > 0.3:  # blocked (e.g. fingers on a box)
                    return False
            else:
                still_since = None
        return False

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2)
        self._executor.shutdown()
        self.node.destroy_node()
