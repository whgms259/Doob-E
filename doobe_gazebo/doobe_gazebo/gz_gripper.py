#!/usr/bin/env python3
# v1.4 | 2026.05.06 | ATTACH_RADIUS 0.20 → 0.05m (Phase 4 정밀 grasp 검증)

"""Bridge node: `/gz/gripper/cmd` (close/open) → DetachableJoint attach/detach topics.

Flow:
  sim_gripper.RG.close_gripper()
    → publishes std_msgs/String("close") on /gz/gripper/cmd
    → this node:
        1. lookup TF of `attach_link`
        2. find spawned object (bolt_*/nut_*) closest to attach_link
        3. publish std_msgs/Empty on /gz/attach/<object_name>
        4. remember <object_name> as currently held

  sim_gripper.RG.open_gripper()
    → publishes std_msgs/String("open") on /gz/gripper/cmd
    → this node publishes Empty on /gz/detach/<object_name> if anything held

Object positions are read from the bridged Gazebo pose topic
  /world/<world>/dynamic_pose/info  (bridged as tf2_msgs/TFMessage).
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from std_msgs.msg import Empty, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


WORLD_NAME = "doobe"
ATTACH_LINK_FRAME = "attach_link"
ROBOT_BASE_FRAME = "world"  # robot_state_publisher publishes from `world`
TARGET_PREFIXES = ("bolt_", "nut_")
ATTACH_RADIUS_M = 0.05  # 5cm — IK 정밀 도달 + target 정확성 양쪽 검증
PRE_DETACH_DURATION_SEC = 3.0  # spam detach this long after first sight


class GzGripperBridge(Node):
    def __init__(self):
        super().__init__("gz_gripper_bridge")

        # Latest pose for each spawned model (frame_id == WORLD_NAME)
        self._object_poses: dict[str, tuple[float, float, float]] = {}
        self._held_object: str | None = None
        # Per-object publishers, lazily created on first use
        self._attach_pubs: dict[str, rclpy.publisher.Publisher] = {}
        self._detach_pubs: dict[str, rclpy.publisher.Publisher] = {}
        # When each object was first seen (used to keep spamming detach
        # for PRE_DETACH_DURATION_SEC since plugin auto-attach happens
        # after Configure but before the first pre-detach can take effect)
        self._first_seen_at: dict[str, "rclpy.time.Time"] = {}

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        # Pose info bridged from /world/<WORLD>/dynamic_pose/info → TFMessage
        # (configured via ros_gz_bridge in launch file)
        self.create_subscription(
            TFMessage,
            f"/world/{WORLD_NAME}/dynamic_pose/info",
            self._on_pose_info,
            qos,
        )

        self.create_subscription(String, "/gz/gripper/cmd", self._on_cmd, 10)

        self.get_logger().info(
            f"gz_gripper_bridge: listening /gz/gripper/cmd, "
            f"tracking objects with prefix {TARGET_PREFIXES} "
            f"around frame '{ATTACH_LINK_FRAME}' (radius {ATTACH_RADIUS_M*100:.0f}cm)"
        )

    def _on_pose_info(self, msg: TFMessage):
        now = self.get_clock().now()
        for tf in msg.transforms:
            child = tf.child_frame_id
            if not child.startswith(TARGET_PREFIXES):
                continue
            t = tf.transform.translation
            self._object_poses[child] = (t.x, t.y, t.z)

            # Pre-detach phase: dynamic_pose fires ~60Hz, so we publish
            # detach at that rate for the first PRE_DETACH_DURATION_SEC.
            # This defeats the race where plugin's auto-attach (in PreUpdate)
            # runs after our first detach has already been processed.
            first_seen = self._first_seen_at.get(child)
            if first_seen is None:
                self._first_seen_at[child] = now
                self.get_logger().info(
                    f"pre-detach phase started for {child} "
                    f"({PRE_DETACH_DURATION_SEC:.1f}s)"
                )
                self._detach_pub(child).publish(Empty())
                continue

            elapsed = (now - first_seen).nanoseconds / 1e9
            # Skip pre-detach for the object we're holding by user command
            if elapsed < PRE_DETACH_DURATION_SEC and child != self._held_object:
                self._detach_pub(child).publish(Empty())

    def _on_cmd(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd == "close":
            self._handle_close()
        elif cmd == "open":
            self._handle_open()
        else:
            self.get_logger().warn(f"unknown gripper cmd: {msg.data!r}")

    def _attach_pub(self, name: str):
        if name not in self._attach_pubs:
            self._attach_pubs[name] = self.create_publisher(
                Empty, f"/gz/attach/{name}", 10
            )
        return self._attach_pubs[name]

    def _detach_pub(self, name: str):
        if name not in self._detach_pubs:
            self._detach_pubs[name] = self.create_publisher(
                Empty, f"/gz/detach/{name}", 10
            )
        return self._detach_pubs[name]

    def _attach_link_world(self) -> tuple[float, float, float] | None:
        try:
            tf = self._tf_buffer.lookup_transform(
                ROBOT_BASE_FRAME,
                ATTACH_LINK_FRAME,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5),
            )
        except Exception as exc:
            self.get_logger().warn(f"TF lookup {ROBOT_BASE_FRAME}→{ATTACH_LINK_FRAME} failed: {exc}")
            return None
        t = tf.transform.translation
        return (t.x, t.y, t.z)

    def _handle_close(self):
        if self._held_object is not None:
            self.get_logger().info(f"close: already holding {self._held_object}, ignoring")
            return

        attach_xyz = self._attach_link_world()
        if attach_xyz is None:
            return
        if not self._object_poses:
            self.get_logger().warn("close: no object poses received yet — pose bridge running?")
            return

        ax, ay, az = attach_xyz
        self.get_logger().info(
            f"close: attach_link at ({ax:.3f}, {ay:.3f}, {az:.3f})"
        )

        ranked = []
        for name, (x, y, z) in self._object_poses.items():
            d = math.sqrt((x - ax) ** 2 + (y - ay) ** 2 + (z - az) ** 2)
            ranked.append((d, name, (x, y, z)))
        ranked.sort()
        for d, name, (x, y, z) in ranked:
            self.get_logger().info(
                f"  {name} @ ({x:.3f}, {y:.3f}, {z:.3f}) → {d*100:.1f}cm"
            )

        nearest_dist, nearest_name, _ = ranked[0]
        if nearest_dist > ATTACH_RADIUS_M:
            self.get_logger().info(
                f"close: nearest {nearest_name} ({nearest_dist*100:.1f}cm) "
                f"is outside radius {ATTACH_RADIUS_M*100:.0f}cm"
            )
            return

        # Publish a few times — DetachableJoint subscriber may not be up
        # immediately after spawn, and Empty messages are cheap
        pub = self._attach_pub(nearest_name)
        for _ in range(3):
            pub.publish(Empty())
            time.sleep(0.05)

        self._held_object = nearest_name
        self.get_logger().info(
            f"close: attached {nearest_name} at {nearest_dist*100:.1f}cm from {ATTACH_LINK_FRAME}"
        )

    def _handle_open(self):
        if self._held_object is None:
            self.get_logger().info("open: nothing held, no-op")
            return
        name = self._held_object
        pub = self._detach_pub(name)
        for _ in range(3):
            pub.publish(Empty())
            time.sleep(0.05)
        self._held_object = None
        self.get_logger().info(f"open: detached {name}")


def main(args=None):
    rclpy.init(args=args)
    node = GzGripperBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
