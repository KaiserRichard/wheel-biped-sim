#!/usr/bin/env python3
"""Small ROS 2 effort command source for the 10 s HAL demo."""

from __future__ import annotations

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class EffortSineController(Node):
    def __init__(self) -> None:
        super().__init__("wbr_effort_sine_controller")
        self.publisher = self.create_publisher(
            Float64MultiArray, "/effort_forward_controller/commands", 10
        )
        self.started_at = self.get_clock().now()
        self.timer = self.create_timer(1.0 / 333.0, self.publish_command)

    def publish_command(self) -> None:
        elapsed = (self.get_clock().now() - self.started_at).nanoseconds * 1e-9
        message = Float64MultiArray()
        message.data = [
            0.1 * math.cos(math.pi * elapsed + index * math.pi / 6.0)
            for index in range(6)
        ]
        self.publisher.publish(message)


def main() -> None:
    rclpy.init()
    node = EffortSineController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
