#!/usr/bin/env python3
"""DooB-E 토픽 wire 통합 smoke test.

하드웨어 없이 노드 간 JSON 메시지 흐름이 끊기는 곳이 없는지 빠르게 확인.

전제: software_only.launch.py(또는 all.launch.py headless:=true)가 별도 터미널에서 띄워져 있음.

  Terminal 1:  ros2 launch doobe_bringup software_only.launch.py
  Terminal 2:  ros2 run doobe_bringup smoke_test

검증 시나리오 4가지 (server.py 골든패스 동등):

  1. PICK 의도: command "빨간 볼트 잡아줘" + vision에 red bolt 1개
                → /robot/target_candidate가 정확한 형식으로 publish 되는지
  2. SORT 의도: command "정리해줘" + vision에 bolts 다수
                → /robot/sort_task가 publish 되는지
  3. PICK 미스: vision에 매칭 객체 없음 → target_candidate publish 안 됨
  4. STOP: action="stop" → publish 0건

각 시나리오 결과는 stdout으로 PASS/FAIL 출력.
"""
from __future__ import annotations

import json
import sys
import time
from typing import Any, Dict, List, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


SETUP_DELAY = 1.0       # 노드 sub/pub discovery 대기
TIMEOUT = 3.0           # 시나리오당 응답 대기 (초)


# ---------------------------------------------------------------------------
# Test harness node
# ---------------------------------------------------------------------------

class SmokeTester(Node):
    def __init__(self) -> None:
        super().__init__("doobe_smoke_tester")
        # Publishers (we inject as if vision_node and stt_node sent these)
        self.cmd_pub = self.create_publisher(String, "/system/command", 10)
        self.vision_pub = self.create_publisher(String, "/vision/detected_objects", 10)
        # Subscribers (we observe what target_selector_node emits)
        self.target_msgs: List[Dict[str, Any]] = []
        self.sort_msgs: List[Dict[str, Any]] = []
        self.create_subscription(String, "/robot/target_candidate",
                                 lambda m: self.target_msgs.append(json.loads(m.data)), 10)
        self.create_subscription(String, "/robot/sort_task",
                                 lambda m: self.sort_msgs.append(json.loads(m.data)), 10)

    def reset(self) -> None:
        self.target_msgs.clear()
        self.sort_msgs.clear()

    def publish_json(self, pub, payload: Dict[str, Any]) -> None:
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        pub.publish(msg)

    def wait(self, predicate, timeout: float = TIMEOUT) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False


# ---------------------------------------------------------------------------
# Synthetic fixtures
# ---------------------------------------------------------------------------

def red_bolt_vision() -> Dict[str, Any]:
    return {
        "topic": "/vision/detected_objects",
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "frame_id": "camera_depth_optical_frame",
        "coordinate_frame": "camera_depth_optical_frame",
        "coordinate_unit": "mm",
        "image_width": 640,
        "image_height": 480,
        "total_count": 1,
        "objects": [
            {
                "id": "red_bolt_001",
                "category": "bolt",
                "color": "red",
                "shape": None,
                "name": "red bolt",
                "confidence": 0.92,
                "coordinate_frame": "camera_depth_optical_frame",
                "coordinate_unit": "mm",
                "coordinates": {"x": 100.0, "y": -20.0, "z": 500.0},
                "pixel": {"x": 320, "y": 240},
                "depth_mm": 500.0,
                "bbox": {"x_min": 300, "y_min": 220, "x_max": 340, "y_max": 260,
                         "cx": 320, "cy": 240, "mode": "xyxy"},
            }
        ],
    }


def multi_bolt_vision() -> Dict[str, Any]:
    base = red_bolt_vision()
    base["objects"] = [
        {**base["objects"][0], "id": "red_bolt_001"},
        {
            **base["objects"][0],
            "id": "blue_bolt_001",
            "color": "blue",
            "name": "blue bolt",
            "coordinates": {"x": 200.0, "y": -20.0, "z": 500.0},
            "pixel": {"x": 400, "y": 240},
        },
    ]
    base["total_count"] = 2
    return base


def empty_vision() -> Dict[str, Any]:
    base = red_bolt_vision()
    base["objects"] = []
    base["total_count"] = 0
    return base


def pick_command(raw_text: str = "빨간 볼트 잡아줘") -> Dict[str, Any]:
    return {
        "topic": "/system/command",
        "command_id": f"smoke_pick_{int(time.time() * 1000)}",
        "raw_text": raw_text,
        "action": "sort",                     # parser 출력 (실제로는 키워드 fallback로 pick)
        "primary_criteria": None,
        "targets": ["bolt"],
        "exclude": [],
        "keep": [],
        "destinations": None,
    }


def sort_command(raw_text: str = "정리해줘") -> Dict[str, Any]:
    return {
        "topic": "/system/command",
        "command_id": f"smoke_sort_{int(time.time() * 1000)}",
        "raw_text": raw_text,
        "action": "sort",
        "primary_criteria": None,
        "targets": ["bolt", "nut", "tool"],
        "exclude": [],
        "keep": [],
        "destinations": None,
    }


def stop_command() -> Dict[str, Any]:
    return {
        "topic": "/system/command",
        "command_id": f"smoke_stop_{int(time.time() * 1000)}",
        "raw_text": "멈춰",
        "action": "stop",
        "primary_criteria": None,
        "targets": [],
        "exclude": [],
        "keep": [],
        "destinations": None,
    }


# ---------------------------------------------------------------------------
# Scenarios
# ---------------------------------------------------------------------------

def scenario_pick_with_match(t: SmokeTester) -> bool:
    """PICK 의도 + 매칭 객체 → /robot/target_candidate 발행"""
    t.reset()
    t.publish_json(t.vision_pub, red_bolt_vision())
    time.sleep(0.2)
    t.publish_json(t.cmd_pub, pick_command())
    if not t.wait(lambda: len(t.target_msgs) > 0):
        return False
    msg = t.target_msgs[0]
    return (msg.get("topic") == "/robot/target_candidate"
            and msg.get("object_id") == "red_bolt_001"
            and msg.get("color") == "red"
            and msg.get("category") == "bolt")


def scenario_sort_publishes_task(t: SmokeTester) -> bool:
    """SORT 의도 + 다수 객체 → /robot/sort_task 발행"""
    t.reset()
    t.publish_json(t.vision_pub, multi_bolt_vision())
    time.sleep(0.2)
    t.publish_json(t.cmd_pub, sort_command())
    if not t.wait(lambda: len(t.sort_msgs) > 0):
        return False
    msg = t.sort_msgs[0]
    objects = (msg.get("vision") or {}).get("objects") or []
    return (msg.get("topic") == "/robot/sort_task"
            and (msg.get("command") or {}).get("action") == "sort"
            and len(objects) >= 1)


def scenario_pick_no_match(t: SmokeTester) -> bool:
    """PICK 의도 + 매칭 객체 0개 → publish 안 됨"""
    t.reset()
    t.publish_json(t.vision_pub, empty_vision())
    time.sleep(0.2)
    t.publish_json(t.cmd_pub, pick_command(raw_text="노란 너트 잡아줘"))
    # 3초 안에 publish 없으면 PASS
    return not t.wait(lambda: len(t.target_msgs) > 0, timeout=2.0)


def scenario_stop_no_publish(t: SmokeTester) -> bool:
    """action=stop → 어떤 publish도 없음"""
    t.reset()
    t.publish_json(t.vision_pub, multi_bolt_vision())
    time.sleep(0.2)
    t.publish_json(t.cmd_pub, stop_command())
    return not t.wait(
        lambda: len(t.target_msgs) > 0 or len(t.sort_msgs) > 0,
        timeout=2.0,
    )


SCENARIOS = [
    ("PICK 의도 + 매칭 객체", scenario_pick_with_match),
    ("SORT 의도 → sort_task 발행", scenario_sort_publishes_task),
    ("PICK 의도 + 매칭 0개 → silent", scenario_pick_no_match),
    ("STOP → publish 0건", scenario_stop_no_publish),
]


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    tester = SmokeTester()

    print(f"[smoke] discovering subscribers... ({SETUP_DELAY}s)")
    end = time.time() + SETUP_DELAY
    while time.time() < end:
        rclpy.spin_once(tester, timeout_sec=0.1)

    passed = 0
    failed = 0
    for name, scenario in SCENARIOS:
        print(f"[smoke] running: {name}")
        try:
            ok = scenario(tester)
        except Exception as exc:                      # noqa: BLE001
            print(f"  ✗ EXCEPTION: {exc}")
            failed += 1
            continue
        if ok:
            print(f"  ✓ PASS")
            passed += 1
        else:
            print(f"  ✗ FAIL")
            failed += 1

    print()
    print(f"[smoke] result: {passed} passed / {failed} failed")
    tester.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if failed == 0 else 1)


if __name__ == "__main__":
    main()
