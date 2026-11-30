#!/usr/bin/env python3

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class ArmSimulatedTeensy(Node):

    def __init__(self):
        super().__init__("arm_simulated_teensy")

    def run(self):
        self.get_logger().info("arm_simulated_teensy shell running")
        rclpy.spin(self)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = None
    try:
        node = ArmSimulatedTeensy()
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
