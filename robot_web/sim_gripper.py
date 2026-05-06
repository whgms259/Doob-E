#!/usr/bin/env python3
# v1.0 | 2026.05.06 | robot_control.onrobot.RG와 동일 시그니처로 가제보 토픽 발행하는 mock

"""Mock OnRobot RG gripper for Gazebo simulation.

Drop-in replacement for `robot_control.onrobot.RG` — same constructor signature
and same method names (`open_gripper`, `close_gripper`, `open_connection`,
`close_connection`). Instead of Modbus TCP, it publishes std_msgs/String
("open"/"close") on `/gz/gripper/cmd`, where doobe_gazebo's `gz_gripper` bridge
node converts it into per-object DetachableJoint attach/detach commands.

Used when `ROBOT_SIM_MODE=gazebo` (Phase 3 wiring). Creates its own rclpy
Node so it works without modifying the caller's node tree.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class RG:
    def __init__(self, gripper, ip, port):
        # Signature kept identical to robot_control.onrobot.RG; ip/port unused.
        self.gripper = gripper
        if gripper == "rg2":
            self.max_width = 1100
            self.max_force = 400
        elif gripper == "rg6":
            self.max_width = 1600
            self.max_force = 1200
        else:
            self.max_width = 1100
            self.max_force = 400

        if not rclpy.ok():
            rclpy.init()

        self._node = Node("sim_gripper_rg")
        self._pub = self._node.create_publisher(String, "/gz/gripper/cmd", 10)
        self._node.get_logger().info(
            f"sim_gripper.RG initialized (mock for {gripper}, ip={ip}, port={port})"
        )

    # --- Connection no-ops (real RG opens Modbus TCP) ---
    def open_connection(self):
        pass

    def close_connection(self):
        if self._node is not None:
            self._node.destroy_node()
            self._node = None

    # --- Commands ---
    def _send(self, action: str):
        if self._node is None:
            return
        msg = String()
        msg.data = action
        self._pub.publish(msg)
        self._node.get_logger().info(f"sim_gripper → /gz/gripper/cmd '{action}'")

    def close_gripper(self, *args, **kwargs):
        self._send("close")

    def open_gripper(self, *args, **kwargs):
        self._send("open")
