#!/usr/bin/env python3
"""Compatibility entry point for the single-owner, disabled-by-default CommandOwner."""

import rclpy
from dynamuhsim_control.ros_node import CommandOwner


def main() -> None:
    rclpy.init()
    node = CommandOwner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
