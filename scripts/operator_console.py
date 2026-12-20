#!/usr/bin/env python3
"""Terminal operator for real-robot GPT-GEAR episodes (OMNITEC_TARGET=real; see docs/hardware.md).

Shows each query from <ns>/task/operator_query and sends what you type to <ns>/task/operator_verdict.
It is the simplest client of that interface, and a reference for a custom ROS node.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/operator_console.py [--namespace omnitec_bot]

Type the answer and Enter: 'ready' after placing the boxes, 'y' / 'n' after a release or at the end,
'abort' at any time (also between queries) to stop the episode as a failure.
"""
import argparse
import json
import sys
import threading

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--namespace", default=None, help="robot namespace (default: $OMNITEC_ROS_NAMESPACE or omnitec_bot)")
    args = parser.parse_args()
    import os
    ns = "/" + (args.namespace or os.environ.get("OMNITEC_ROS_NAMESPACE") or "omnitec_bot").strip("/")

    rclpy.init()
    node = rclpy.create_node("omnitec_operator_console")
    pub = node.create_publisher(String, f"{ns}/task/operator_verdict", 10)
    seen = set()

    def on_query(msg):
        q = json.loads(msg.data)
        key = (q.get("id"), q.get("stamp"), "answered" in q)
        if key in seen:
            return
        seen.add(key)
        if "answered" in q:
            print(f"  -> query {q['id']} answered: {q['answered']}", flush=True)
            return
        print(f"\n[{q['kind']}] {q['question']}\n  answers: {', '.join(q['answers'])}", flush=True)
        boxes = q.get("details", {}).get("boxes_base_m")
        if boxes:
            for name, p in boxes.items():
                print(f"    {name:5s} x={p[0]:+.3f}  y={p[1]:+.3f}  (base_link, metres)", flush=True)
        print("> ", end="", flush=True)

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, f"{ns}/task/operator_query", on_query, latched)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print(f"operator console on {ns}/task/operator_query -> {ns}/task/operator_verdict (Ctrl-D to quit)", flush=True)
    try:
        for line in sys.stdin:
            word = line.strip().lower()
            if word:
                pub.publish(String(data=word))
                print(f"  sent '{word}'", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
