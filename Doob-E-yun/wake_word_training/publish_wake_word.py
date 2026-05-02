#!/usr/bin/env python3
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from wakeup_word import WakeupWord


class WakeWordPublisher(Node):
    def __init__(self, topic):
        super().__init__("doobe_wake_word_publisher")
        self.publisher = self.create_publisher(String, topic, 10)
        self.topic = topic
        self.event_id = 0

    def publish_detection(self, wake_word):
        self.event_id += 1
        payload = {
            "topic": self.topic,
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "state": "detected",
            "event_id": self.event_id,
            "wake_word": wake_word,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.publisher.publish(msg)
        self.get_logger().info(f"wake word detected: {wake_word} event_id={self.event_id}")


def main():
    parser = argparse.ArgumentParser(description="Publish Doob-E wake word events to ROS2.")
    parser.add_argument("--model", default="models/doobE.pkl", help="wake word classifier path")
    parser.add_argument("--threshold", type=float, default=0.5, help="wake word detection threshold")
    parser.add_argument("--device", type=int, default=10, help="sounddevice input device index")
    parser.add_argument("--topic", default="/voice/wake_word", help="ROS2 topic to publish")
    parser.add_argument("--wake-word", default="두비야", help="wake word label")
    args = parser.parse_args()

    rclpy.init()
    node = WakeWordPublisher(args.topic)
    detector = WakeupWord(model_path=args.model, threshold=args.threshold, device=args.device)

    try:
        node.get_logger().info(
            f"waiting for wake word '{args.wake_word}' on audio device {args.device}"
        )
        while rclpy.ok():
            detector.wait_for_wakeword()
            node.publish_detection(args.wake_word)
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        detector.stop_stream()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
