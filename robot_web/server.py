#!/usr/bin/env python3
import json
import os
import sys
import threading
import time
import wave
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from tempfile import NamedTemporaryFile


HOST = "0.0.0.0"
PORT = int(os.environ.get("ROBOT_WEB_PORT", "8000"))
COLOR_IMAGE_TOPIC = os.environ.get("ROBOT_COLOR_TOPIC", "/camera/camera/color/image_raw")
DEPTH_IMAGE_TOPIC = os.environ.get("ROBOT_DEPTH_TOPIC", "/camera/camera/aligned_depth_to_color/image_raw")
CAMERA_INFO_TOPIC = os.environ.get("ROBOT_CAMERA_INFO_TOPIC", "/camera/camera/color/camera_info")
STREAM_FPS = float(os.environ.get("ROBOT_STREAM_FPS", "15"))
YOLO_ENABLED = os.environ.get("ROBOT_YOLO_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
YOLO_MODEL_PATH = os.environ.get("ROBOT_YOLO_MODEL", os.path.expanduser("~/.config/Ultralytics/yoloe-26l-seg.pt"))
YOLO_FPS = float(os.environ.get("ROBOT_YOLO_FPS", "5"))
WAKE_WORD_ENABLED = os.environ.get("ROBOT_WAKE_WORD_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
WAKE_WORD_DEVICE = int(os.environ.get("ROBOT_WAKE_WORD_DEVICE", "10"))
WAKE_WORD_THRESHOLD = float(os.environ.get("ROBOT_WAKE_WORD_THRESHOLD", "0.5"))
WAKE_WORD_LABEL = os.environ.get("ROBOT_WAKE_WORD_LABEL", "두비야")
WAKE_WORD_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "Doob-E-yun", "wake_word_training"))
WAKE_WORD_MODEL = os.environ.get("ROBOT_WAKE_WORD_MODEL", os.path.join(WAKE_WORD_DIR, "models", "doobE.pkl"))
STT_ENABLED = os.environ.get("ROBOT_STT_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
STT_RECORD_SECONDS = float(os.environ.get("ROBOT_STT_RECORD_SECONDS", "5"))
STT_DEVICE = int(os.environ.get("ROBOT_STT_DEVICE", str(WAKE_WORD_DEVICE)))
STT_SAMPLE_RATE = int(os.environ.get("ROBOT_STT_SAMPLE_RATE", "16000"))
SUNGYU_STT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "Doob-E-sungyu", "stt", "stt"))
STT_ENV_FILE = os.environ.get("ROBOT_STT_ENV_FILE", os.path.join(SUNGYU_STT_DIR, ".env"))
YOLO_CLASSES = ["red bolt", "blue bolt", "green bolt", "yellow bolt"]
YOLO_CLASS_COLORS = {
    "red bolt": (0, 0, 255),
    "blue bolt": (255, 100, 0),
    "green bolt": (0, 255, 0),
    "yellow bolt": (0, 255, 255),
}

STATE_LOCK = threading.Lock()
FRAME_LOCK = threading.Lock()
FRAMES = {
    "color": None,
    "depth": None,
}
APP_STATE = {
    "vision": {
        "topic": "/vision/detected_objects",
        "timestamp": "2026-04-30T15:00:00Z",
        "total_count": 3,
        "objects": [
            {
                "id": "obj_001",
                "category": "bolt",
                "color": "red",
                "shape": "hexagon",
                "coordinates": {"x": 125.5, "y": 340.2, "z": 15.0},
            },
            {
                "id": "obj_002",
                "category": "nut",
                "color": "yellow",
                "shape": "square",
                "coordinates": {"x": 260.8, "y": 211.4, "z": 18.0},
            },
            {
                "id": "obj_003",
                "category": "tool",
                "name": "wrench",
                "color": None,
                "shape": None,
                "coordinates": {"x": 400.1, "y": 120.5, "z": 20.0},
            },
        ],
    },
    "command": {
        "topic": "/system/command",
        "command_id": "cmd_1001",
        "raw_text": "모양에 따라 볼트, 너트를 각각 정리해주고 공구 또한 공구통에 정리해줘.",
        "action": "sort",
        "primary_criteria": "shape",
        "targets": ["bolt", "nut", "tool"],
        "destinations": {
            "square": "box_A",
            "triangle": "box_B",
            "hexagon": "box_C",
            "cross": "box_D",
            "tool": "toolbox_main",
        },
    },
    "robot": {
        "topic": "/robot/status",
        "timestamp": "2026-04-30T15:00:05Z",
        "state": "moving",
        "current_target_id": "obj_001",
        "task_progress": {"current": 1, "total": 8},
        "message": "빨간색 육각 볼트를 box_C로 이동 중입니다.",
        "raw_text": "빨간색 육각 볼트 잡아서 C 상자에 넣어줘",
    },
    "voice": {
        "topic": "/voice/wake_word",
        "timestamp": None,
        "state": "idle",
        "event_id": 0,
        "wake_word": None,
        "confidence": None,
    },
}


def split_detection_label(label):
    parts = str(label or "unknown").split()
    color = parts[0] if len(parts) > 1 else None
    category = parts[-1] if parts else "unknown"
    return color, category


def update_state(section, payload):
    with STATE_LOCK:
        APP_STATE[section] = payload


def read_state():
    with STATE_LOCK:
        return json.loads(json.dumps(APP_STATE, ensure_ascii=False))


def update_frame(kind, frame):
    with FRAME_LOCK:
        FRAMES[kind] = frame


def read_frame(kind):
    with FRAME_LOCK:
        return FRAMES.get(kind)


def publish_wake_word_event(confidence=None):
    current = read_state().get("voice", {})
    update_state("voice", {
        "topic": "/voice/wake_word",
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "state": "detected",
        "event_id": int(current.get("event_id") or 0) + 1,
        "wake_word": WAKE_WORD_LABEL,
        "confidence": confidence,
    })


def update_voice_state(state, **extra):
    current = read_state().get("voice", {})
    payload = {
        "topic": current.get("topic", "/voice/wake_word"),
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "state": state,
        "event_id": int(current.get("event_id") or 0),
        "wake_word": current.get("wake_word"),
        "confidence": current.get("confidence"),
    }
    payload.update(extra)
    update_state("voice", payload)


def load_stt_tools():
    if SUNGYU_STT_DIR not in sys.path:
        sys.path.insert(0, SUNGYU_STT_DIR)
    try:
        from dotenv import load_dotenv
        load_dotenv(STT_ENV_FILE)
    except Exception as exc:
        print(f"[robot_web] dotenv load skipped: {exc}")
    from command_parser import parse_command
    from openai import OpenAI
    import numpy as np
    import sounddevice as sd
    return parse_command, OpenAI, np, sd


def record_fixed_seconds(sd, np):
    sample_count = int(STT_SAMPLE_RATE * STT_RECORD_SECONDS)
    print(f"[robot_web] Recording command for {STT_RECORD_SECONDS:.1f}s on device={STT_DEVICE}")
    audio = sd.rec(
        sample_count,
        samplerate=STT_SAMPLE_RATE,
        channels=1,
        dtype="int16",
        device=STT_DEVICE,
    )
    sd.wait()
    return np.asarray(audio, dtype=np.int16).reshape(-1)


def write_wav_temp(audio):
    tmp = NamedTemporaryFile(suffix=".wav", delete=False)
    tmp_path = tmp.name
    tmp.close()
    with wave.open(tmp_path, "wb") as wav_file:
        wav_file.setnchannels(1)
        wav_file.setsampwidth(2)
        wav_file.setframerate(STT_SAMPLE_RATE)
        wav_file.writeframes(audio.tobytes())
    return tmp_path


def transcribe_audio(OpenAI, audio):
    client = OpenAI()
    tmp_path = write_wav_temp(audio)
    try:
        with open(tmp_path, "rb") as audio_file:
            response = client.audio.transcriptions.create(
                model="gpt-4o-transcribe",
                file=audio_file,
                language="ko",
            )
        return response.text
    finally:
        Path(tmp_path).unlink(missing_ok=True)


def capture_and_parse_command():
    if not STT_ENABLED:
        update_voice_state("heard")
        return
    try:
        parse_command, OpenAI, np, sd = load_stt_tools()
        update_voice_state("recording")
        audio = record_fixed_seconds(sd, np)
        if not len(audio):
            update_voice_state("error", error="empty_audio")
            return

        update_voice_state("transcribing")
        transcript = transcribe_audio(OpenAI, audio)
        print(f"[robot_web] STT transcript: {transcript}")

        update_voice_state("parsing", transcript=transcript)
        command = parse_command(transcript)
        update_state("command", command)
        update_voice_state("command_ready", transcript=transcript, command_id=command.get("command_id"))
        print(f"[robot_web] Command parsed: {json.dumps(command, ensure_ascii=False)}")
    except Exception as exc:
        update_voice_state("error", error=str(exc))
        print(f"[robot_web] STT command pipeline failed: {exc}")


def start_wake_word_listener():
    if not WAKE_WORD_ENABLED:
        print("[robot_web] Wake word listener disabled by ROBOT_WAKE_WORD_ENABLED.")
        return

    def listen():
        try:
            if WAKE_WORD_DIR not in sys.path:
                sys.path.insert(0, WAKE_WORD_DIR)
            from wakeup_word import WakeupWord
        except Exception as exc:
            print(f"[robot_web] Wake word import failed: {exc}")
            return

        if not os.path.exists(WAKE_WORD_MODEL):
            print(f"[robot_web] Wake word model not found: {WAKE_WORD_MODEL}")
            return

        try:
            detector = WakeupWord(
                model_path=WAKE_WORD_MODEL,
                threshold=WAKE_WORD_THRESHOLD,
                device=WAKE_WORD_DEVICE,
            )
        except Exception as exc:
            print(f"[robot_web] Wake word setup failed: {exc}")
            return

        print(
            f"[robot_web] Wake word listening: '{WAKE_WORD_LABEL}' "
            f"device={WAKE_WORD_DEVICE} threshold={WAKE_WORD_THRESHOLD}"
        )
        try:
            while True:
                detector.wait_for_wakeword()
                publish_wake_word_event()
                print(f"[robot_web] Wake word detected: {WAKE_WORD_LABEL}")
                capture_and_parse_command()
        except Exception as exc:
            print(f"[robot_web] Wake word listener stopped: {exc}")
        finally:
            detector.stop_stream()

    threading.Thread(target=listen, daemon=True).start()


class RobotWebHandler(SimpleHTTPRequestHandler):
    def send_json(self, payload, status=200):
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/api/status":
            self.send_json(read_state())
            return
        if self.path == "/api/camera/color.mjpg":
            self.stream_mjpeg("color")
            return
        if self.path == "/api/camera/depth.mjpg":
            self.stream_mjpeg("depth")
            return
        super().do_GET()

    def do_POST(self):
        if self.path != "/api/command":
            self.send_json({"error": "not_found"}, status=404)
            return

        length = int(self.headers.get("Content-Length", "0"))
        try:
            payload = json.loads(self.rfile.read(length).decode("utf-8"))
            update_state("command", payload)
            self.send_json({"ok": True})
        except json.JSONDecodeError as exc:
            self.send_json({"ok": False, "error": str(exc)}, status=400)

    def stream_mjpeg(self, kind):
        self.send_response(200)
        self.send_header("Age", "0")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Pragma", "no-cache")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()

        delay = 1.0 / max(STREAM_FPS, 1.0)
        while True:
            frame = read_frame(kind)
            if frame is None:
                time.sleep(0.1)
                continue

            try:
                self.wfile.write(b"--frame\r\n")
                self.wfile.write(b"Content-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii"))
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
                time.sleep(delay)
            except (BrokenPipeError, ConnectionResetError):
                break


def start_ros_bridge():
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import CameraInfo, Image
        from std_msgs.msg import String
    except ImportError:
        print("[robot_web] ROS2 Python packages not found. Serving mock /api/status only.")
        return

    try:
        import cv2
        import numpy as np
        from cv_bridge import CvBridge
    except ImportError:
        cv2 = None
        np = None
        CvBridge = None
        print("[robot_web] cv2/cv_bridge not found. ROS JSON bridge is available, camera stream is disabled.")

    try:
        from ultralytics import YOLO
    except ImportError:
        YOLO = None

    class RobotWebBridge(Node):
        def __init__(self):
            super().__init__("robot_web_bridge")
            self.create_subscription(String, "/vision/detected_objects", self.on_vision, 10)
            self.create_subscription(String, "/system/command", self.on_command, 10)
            self.create_subscription(String, "/robot/status", self.on_robot, 10)
            self.create_subscription(String, "/voice/wake_word", self.on_voice, 10)
            self.bridge = CvBridge() if CvBridge else None
            self.color_frame = None
            self.depth_frame = None
            self.intrinsics = None
            self.yolo_model = None
            if self.bridge:
                self.create_subscription(Image, COLOR_IMAGE_TOPIC, self.on_color_image, 10)
                self.create_subscription(Image, DEPTH_IMAGE_TOPIC, self.on_depth_image, 10)
                self.create_subscription(CameraInfo, CAMERA_INFO_TOPIC, self.on_camera_info, 10)
                self.setup_yolo()
            self.get_logger().info("Subscribed to /vision/detected_objects, /system/command, /robot/status, /voice/wake_word")
            if self.bridge:
                self.get_logger().info(f"Streaming color image topic: {COLOR_IMAGE_TOPIC}")
                self.get_logger().info(f"Streaming depth image topic: {DEPTH_IMAGE_TOPIC}")
                self.get_logger().info(f"Camera info topic: {CAMERA_INFO_TOPIC}")

        def setup_yolo(self):
            if not YOLO_ENABLED:
                self.get_logger().info("YOLO detection disabled by ROBOT_YOLO_ENABLED.")
                return
            if YOLO is None:
                self.get_logger().warn("ultralytics is not installed. YOLO bounding boxes are disabled.")
                return
            if not os.path.exists(YOLO_MODEL_PATH):
                self.get_logger().warn(f"YOLO model not found: {YOLO_MODEL_PATH}")
                return
            try:
                self.yolo_model = YOLO(YOLO_MODEL_PATH)
                self.yolo_model.set_classes(YOLO_CLASSES)
                period = 1.0 / max(YOLO_FPS, 0.1)
                self.create_timer(period, self.run_yolo_detection)
                self.get_logger().info(f"YOLOE model loaded: {YOLO_MODEL_PATH}")
                self.get_logger().info(f"YOLO classes: {YOLO_CLASSES}")
            except Exception as exc:
                self.yolo_model = None
                self.get_logger().warn(f"YOLO model load failed: {exc}")

        def parse_json(self, msg, section):
            try:
                update_state(section, json.loads(msg.data))
            except json.JSONDecodeError as exc:
                self.get_logger().warn(f"Invalid JSON on {section}: {exc}")

        def on_vision(self, msg):
            self.parse_json(msg, "vision")

        def on_command(self, msg):
            self.parse_json(msg, "command")

        def on_robot(self, msg):
            self.parse_json(msg, "robot")

        def on_voice(self, msg):
            try:
                payload = json.loads(msg.data)
            except json.JSONDecodeError:
                payload = {"wake_word": msg.data}

            current = read_state().get("voice", {})
            update_state("voice", {
                "topic": payload.get("topic", "/voice/wake_word"),
                "timestamp": payload.get("timestamp", time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())),
                "state": payload.get("state", "detected"),
                "event_id": int(current.get("event_id") or 0) + 1,
                "wake_word": payload.get("wake_word", "두비야"),
                "confidence": payload.get("confidence"),
            })

        def on_camera_info(self, msg):
            self.intrinsics = {
                "fx": msg.k[0],
                "fy": msg.k[4],
                "ppx": msg.k[2],
                "ppy": msg.k[5],
            }

        def encode_jpeg(self, image):
            ok, buffer = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
            if not ok:
                return None
            return buffer.tobytes()

        def on_color_image(self, msg):
            if not self.bridge:
                return
            try:
                image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                self.color_frame = image
                frame = self.encode_jpeg(image)
                if frame:
                    update_frame("color", frame)
            except Exception as exc:
                self.get_logger().warn(f"Color image conversion failed: {exc}")

        def on_depth_image(self, msg):
            if not self.bridge:
                return
            try:
                depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
                self.depth_frame = depth
                colorized = self.colorize_depth(depth)
                self.draw_detections(colorized)
                frame = self.encode_jpeg(colorized)
                if frame:
                    update_frame("depth", frame)
            except Exception as exc:
                self.get_logger().warn(f"Depth image conversion failed: {exc}")

        def colorize_depth(self, depth):
            depth = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0)
            if depth.dtype != np.uint8:
                depth = cv2.normalize(depth, None, 0, 255, cv2.NORM_MINMAX)
                depth = depth.astype(np.uint8)
            return cv2.applyColorMap(depth, cv2.COLORMAP_TURBO)

        def get_depth_at(self, x, y):
            if self.depth_frame is None:
                return None
            h, w = self.depth_frame.shape[:2]
            x1, y1 = max(0, x - 2), max(0, y - 2)
            x2, y2 = min(w, x + 3), min(h, y + 3)
            patch = self.depth_frame[y1:y2, x1:x2]
            valid = patch[patch > 0]
            return float(np.median(valid)) if len(valid) else None

        def pixel_to_3d(self, x, y, z_mm):
            if self.intrinsics is None:
                return None
            z = z_mm / 1000.0
            x_m = (x - self.intrinsics["ppx"]) * z / self.intrinsics["fx"]
            y_m = (y - self.intrinsics["ppy"]) * z / self.intrinsics["fy"]
            return x_m, y_m, z

        def run_yolo_detection(self):
            if self.yolo_model is None or self.color_frame is None:
                return
            try:
                image = self.color_frame.copy()
                height, width = image.shape[:2]
                results = self.yolo_model(image, verbose=False)
                objects = []
                for result in results:
                    for index, box in enumerate(result.boxes):
                        cls_name = result.names[int(box.cls)]
                        conf = float(box.conf)
                        x1, y1, x2, y2 = map(int, box.xyxy[0])
                        cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                        z_mm = self.get_depth_at(cx, cy)
                        coords = self.pixel_to_3d(cx, cy, z_mm) if z_mm else None
                        color_name, category = split_detection_label(cls_name)
                        object_id = f"{category}_{index + 1:03d}"
                        coordinates = {
                            "x": round(coords[0], 4) if coords else cx,
                            "y": round(coords[1], 4) if coords else cy,
                            "z": round(coords[2], 4) if coords else (round(z_mm / 1000.0, 4) if z_mm else 0),
                        }
                        objects.append({
                            "id": object_id,
                            "category": category,
                            "name": cls_name,
                            "color": color_name,
                            "shape": None,
                            "confidence": round(conf, 4),
                            "bbox": {
                                "x_min": x1,
                                "y_min": y1,
                                "x_max": x2,
                                "y_max": y2,
                                "width": x2 - x1,
                                "height": y2 - y1,
                                "cx": cx,
                                "cy": cy,
                            },
                            "pixel": {"x": cx, "y": cy},
                            "depth_mm": z_mm,
                            "coordinates": coordinates,
                        })

                update_state("vision", {
                    "topic": "/vision/detected_objects",
                    "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                    "frame_id": "camera_depth_optical_frame",
                    "image_width": width,
                    "image_height": height,
                    "total_count": len(objects),
                    "objects": objects,
                })
            except Exception as exc:
                self.get_logger().warn(f"YOLO detection failed: {exc}")

        def draw_detections(self, image):
            vision = read_state().get("vision", {})
            source_width = vision.get("image_width") or image.shape[1]
            source_height = vision.get("image_height") or image.shape[0]
            scale_x = image.shape[1] / max(source_width, 1)
            scale_y = image.shape[0] / max(source_height, 1)
            for obj in vision.get("objects", []):
                bbox = obj.get("bbox") or {}
                if not bbox:
                    continue
                x1 = int((bbox.get("x_min") or bbox.get("x1") or bbox.get("left") or 0) * scale_x)
                y1 = int((bbox.get("y_min") or bbox.get("y1") or bbox.get("top") or 0) * scale_y)
                x2 = int((bbox.get("x_max") or bbox.get("x2") or (bbox.get("x", 0) + bbox.get("width", 0))) * scale_x)
                y2 = int((bbox.get("y_max") or bbox.get("y2") or (bbox.get("y", 0) + bbox.get("height", 0))) * scale_y)
                label = obj.get("name") or obj.get("category") or "object"
                conf = obj.get("confidence")
                if conf is not None:
                    label = f"{label} {float(conf):.2f}"
                color = YOLO_CLASS_COLORS.get(obj.get("name"), (0, 255, 0))
                cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
                cv2.putText(image, label, (x1, max(18, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

    def spin():
        rclpy.init()
        node = RobotWebBridge()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    threading.Thread(target=spin, daemon=True).start()


def main():
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    start_ros_bridge()
    start_wake_word_listener()
    server = ThreadingHTTPServer((HOST, PORT), RobotWebHandler)
    print(f"[robot_web] Serving on http://127.0.0.1:{PORT}")
    print("[robot_web] API: GET /api/status")
    print("[robot_web] Camera: GET /api/camera/color.mjpg")
    print("[robot_web] Camera: GET /api/camera/depth.mjpg")
    print(f"[robot_web] YOLO: {'enabled' if YOLO_ENABLED else 'disabled'} ({YOLO_MODEL_PATH})")
    print(f"[robot_web] Wake word: {'enabled' if WAKE_WORD_ENABLED else 'disabled'} ({WAKE_WORD_MODEL})")
    print(f"[robot_web] STT: {'enabled' if STT_ENABLED else 'disabled'} record={STT_RECORD_SECONDS:.1f}s device={STT_DEVICE}")
    server.serve_forever()


if __name__ == "__main__":
    main()
