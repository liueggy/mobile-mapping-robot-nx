#!/usr/bin/env python3
"""C50C velocity translator relay: /cmd_vel -> /c50c/cmd_vel.

Web stack (unitree-b2-slam-web) publishes velocity on /cmd_vel (safety
supervisor gating topo nav, and zero-cmd on stop events). The C50C STM32
bridge subscribes /c50c/cmd_vel only. This relay forwards, clamps to the
C50C low-speed limits (linear.x |0.15| m/s, angular.z |0.4| rad/s), forces
other axes to zero, and publishes a zero stop if upstream goes silent for
more than 0.25 s (below the bridge's 0.3 s cmd_timeout) so motors always
end up stopped when the command stream dies.
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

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


def main() -> None:
    rclpy.init()
    node = Node("c50c_cmd_vel_relay")
    pub = node.create_publisher(Twist, OUT_TOPIC, 10)
    state = {"vx": 0.0, "wz": 0.0, "last": None}

    def on_cmd(msg: Twist) -> None:
        vx, wz = sanitize(msg)
        state["vx"], state["wz"] = vx, wz
        state["last"] = time.monotonic()
        out = Twist()
        out.linear.x, out.angular.z = vx, wz
        pub.publish(out)

    node.create_subscription(Twist, IN_TOPIC, on_cmd, 10)

    period = 1.0 / HEARTBEAT_HZ
    last_tx = time.monotonic()

    def beat() -> None:
        nonlocal last_tx
        now = time.monotonic()
        if now - last_tx < 0.5 * period:
            return
        last_tx = now
        stale = state["last"] is None or now - state["last"] > STALE_SEC
        if stale and (abs(state["vx"]) > 1e-6 or abs(state["wz"]) > 1e-6):
            state["vx"] = state["wz"] = 0.0
        out = Twist()
        out.linear.x = state["vx"]
        out.angular.z = state["wz"]
        pub.publish(out)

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
            pub.publish(zero)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
