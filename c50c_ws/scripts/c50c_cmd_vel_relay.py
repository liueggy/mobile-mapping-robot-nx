#!/usr/bin/env python3
"""C50C velocity translator relay: /cmd_vel -> /c50c/cmd_vel.

Web stack (unitree-b2-slam-web) publishes velocity on /cmd_vel (safety
supervisor gating topo nav, and zero-cmd on stop events). The C50C STM32
bridge subscribes /c50c/cmd_vel only. This relay forwards, clamps to the
C50C low-speed limits (linear.x |0.15| m/s, angular.z |0.4| rad/s), forces
other axes to zero, and forwards nonzero only on fresh upstream receipt (no cached replay),\nthen publishes a zero stop if upstream goes silent for
more than 0.25 s (below the bridge's 0.3 s cmd_timeout) so motors always
end up stopped when the command stream dies.
"""

import json
import math
import re
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String

VX_LIMIT = 0.15
WZ_LIMIT = 0.4
STALE_SEC = 0.25
HEARTBEAT_HZ = 20.0
IN_TOPIC = "/cmd_vel"
OUT_TOPIC = "/c50c/cmd_vel"


def clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


def sanitize(msg: Twist) -> tuple[float, float]:
    values = (msg.linear.x, msg.linear.y, msg.linear.z,
              msg.angular.x, msg.angular.y, msg.angular.z)
    # Validate before min/max: clamp(NaN) can otherwise become a speed limit.
    if not all(math.isfinite(value) for value in values):
        return 0.0, 0.0
    return clamp(msg.linear.x, VX_LIMIT), clamp(msg.angular.z, WZ_LIMIT)


def stale_stop_required(last_cmd_at, now: float) -> bool:
    return last_cmd_at is None or now - last_cmd_at > STALE_SEC


def main() -> None:
    rclpy.init()
    node = Node("c50c_cmd_vel_relay")
    pub = node.create_publisher(Twist, OUT_TOPIC, 10)
    gated_pub = node.create_publisher(String, "/c50c/gated_cmd_vel", 1)
    gate = {"enabled": False, "instance": None, "generation": None, "received": None,
            "discard_next": True}

    def publish(vx, wz):
        out = Twist()
        out.linear.x, out.angular.z = vx, wz
        pub.publish(out)  # Observability only; final bridge does not accept legacy Twist.
        if gate["instance"] is not None:
            command = String()
            command.data = json.dumps({"instance": gate["instance"],
                "generation": gate["generation"], "vx": vx, "wz": wz}, allow_nan=False)
            gated_pub.publish(command)
    state = {"vx": 0.0, "wz": 0.0, "last": None}

    def on_cmd(msg: Twist) -> None:
        vx, wz = sanitize(msg)
        now = time.monotonic()
        # Depth-one subscription can retain one pre-transition Twist. Never
        # stamp that first queued callback with the new enable generation.
        discard = gate["discard_next"]
        gate["discard_next"] = False
        if (discard or not gate["enabled"] or gate["received"] is None
                or now - gate["received"] > 2.5):
            vx = wz = 0.0
        state["vx"], state["wz"] = vx, wz
        state["last"] = now
        publish(vx, wz)

    def on_gate(msg):
        try:
            data = json.loads(msg.data)
            if (not isinstance(data, dict)
                    or set(data) != {"instance", "generation", "enabled", "ready"}
                    or type(data["enabled"]) is not bool or type(data["ready"]) is not bool
                    or type(data["generation"]) is not int or data["generation"] < 0
                    or not isinstance(data["instance"], str)
                    or not re.fullmatch("[0-9a-f]{32}", data["instance"])):
                return
        except (TypeError, ValueError):
            return
        if (data["instance"] == gate["instance"] and gate["generation"] is not None
                and data["generation"] < gate["generation"]):
            return
        changed = (data["instance"], data["generation"]) != (gate["instance"], gate["generation"])
        gate.update(enabled=data["enabled"], instance=data["instance"],
                    generation=data["generation"], received=time.monotonic())
        if changed:
            gate["discard_next"] = True
        if changed or not gate["enabled"]:
            state["vx"] = state["wz"] = 0.0
            state["last"] = None
            publish(0.0, 0.0)

    node.create_subscription(String, "/c50c/motion_state", on_gate, 10)
    node.create_subscription(Twist, IN_TOPIC, on_cmd, 1)

    period = 1.0 / HEARTBEAT_HZ
    last_tx = time.monotonic()

    def beat() -> None:
        nonlocal last_tx
        now = time.monotonic()
        if now - last_tx < 0.5 * period:
            return
        last_tx = now
        if not stale_stop_required(state["last"], now):
            return
        # Never replay a cached nonzero speed after a downstream stop/run toggle.
        state["vx"] = state["wz"] = 0.0
        publish(0.0, 0.0)

    node.create_timer(0.02, beat)
    node.get_logger().info(
        f"c50c relay up: {IN_TOPIC} -> {OUT_TOPIC}, limits vx±{VX_LIMIT} wz±{WZ_LIMIT}, "
        f"stale->{STALE_SEC}s, heartbeat {HEARTBEAT_HZ}Hz")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        zero = Twist()
        for _ in range(5):
            publish(0.0, 0.0)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
