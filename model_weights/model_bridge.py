"""
CoppeliaSim YOLO detection bridge.

Reads RGB images from a CoppeliaSim vision sensor through the ZeroMQ Remote API,
runs YOLO detection, and returns the selected target's bbox centre in pixel
coordinates. It does not issue drone movement commands.

Run this script outside CoppeliaSim while the simulation is running.
"""

from __future__ import annotations

import argparse
import json
import time
from typing import Any

import numpy as np
from ultralytics import YOLO
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

class CoppeliaDetectionBridge:
    def __init__(
        self,
        sensor_path: str = "/Quadcopter/visionSensor",
        weights: str = "yolov8n.pt",
        imgsz: int = 640,
        confidence: float = 0.06,
        class_ids: tuple[int, ...] = (2, 7),  # COCO: car, truck
        target_labels: tuple[str, ...] | None = None,
        host: str = "localhost",
        port: int = 23000,
    ) -> None:
        self.sensor_path = sensor_path
        self.model = YOLO(weights)
        self.imgsz = imgsz
        self.confidence = confidence
        self.class_ids = list(class_ids) if class_ids is not None else None
        self.target_labels = set(target_labels) if target_labels else None
        self.last_center: tuple[float, float] | None = None

        self.client = RemoteAPIClient(host=host, port=port)
        self.sim = self.client.require("sim")
        self.sensor = self.sim.getObject(sensor_path)

    def read_frame(self) -> np.ndarray:
        """Return the current vision sensor image as OpenCV BGR."""
        image, resolution = self.sim.getVisionSensorImg(self.sensor)
        width, height = int(resolution[0]), int(resolution[1])

        # Remote API image data is a byte string, typically RGB, with origin
        # at the bottom-left. Flip vertically and convert RGB to BGR for YOLO.
        rgb = np.frombuffer(image, dtype=np.uint8).reshape(height, width, 3)
        rgb = np.flipud(rgb)
        return np.ascontiguousarray(rgb[:, :, ::-1])

    def detect(self, frame_bgr: np.ndarray | None = None) -> dict[str, Any]:
        """Detect on a supplied BGR frame, or read the configured sensor."""
        if frame_bgr is None:
            frame_bgr = self.read_frame()

        if not isinstance(frame_bgr, np.ndarray) or frame_bgr.size == 0:
            raise ValueError("frame_bgr must be a non-empty NumPy image")
        if frame_bgr.ndim != 3 or frame_bgr.shape[2] != 3:
            raise ValueError("Expected a 3-channel BGR frame")

        height, width = frame_bgr.shape[:2]
        result = self.model(
            frame_bgr,
            imgsz=self.imgsz,
            conf=self.confidence,
            classes=self.class_ids,
            verbose=False,
        )[0]

        candidates = []
        for box in result.boxes:
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
            conf = float(box.conf[0])
            class_id = int(box.cls[0])
            label = str(result.names[class_id])

            if self.target_labels and label not in self.target_labels:
                continue

            center_x = (x1 + x2) / 2.0
            center_y = (y1 + y2) / 2.0
            candidates.append({
                "label": label,
                "class_id": class_id,
                "confidence": conf,
                "bbox_xyxy": [x1, y1, x2, y2],
                "bbox_xywh": [x1, y1, x2 - x1, y2 - y1],
                "center_px": [center_x, center_y],
                "center_normalized": [center_x / width, center_y / height],
            })

        if not candidates:
            self.last_center = None
            return {
                "detected": False,
                "image_width": width,
                "image_height": height,
                "target": None,
                "timestamp": time.time(),
            }

        # Highest confidence initializes selection; afterwards prefer the
        # candidate closest to the previous centre to reduce target switching.
        if self.last_center is None:
            chosen = max(candidates, key=lambda item: item["confidence"])
        else:
            px, py = self.last_center
            chosen = min(
                candidates,
                key=lambda item: (item["center_px"][0] - px) ** 2
                              + (item["center_px"][1] - py) ** 2,
            )

        self.last_center = tuple(chosen["center_px"])
        return {
            "detected": True,
            "image_width": width,
            "image_height": height,
            "target": chosen,
            "timestamp": time.time(),
        }

    def reset_tracking(self) -> None:
        self.last_center = None

    def close(self) -> None:
        """Disconnect the remote API client if supported."""
        close = getattr(self.client, "close", None)
        if callable(close):
            close()

def main() -> None:
    parser = argparse.ArgumentParser(description="CoppeliaSim YOLO detection bridge")
    parser.add_argument("--sensor", default="/Quadcopter/visionSensor")
    parser.add_argument("--weights", default="yolov8n.pt")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--conf", type=float, default=0.06)
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=23000)
    parser.add_argument("--rate", type=float, default=10.0,
                        help="Maximum detection rate in Hz; use 0 for no throttle")
    args = parser.parse_args()

    bridge = CoppeliaDetectionBridge(
        sensor_path=args.sensor,
        weights=args.weights,
        imgsz=args.imgsz,
        confidence=args.conf,
        host=args.host,
        port=args.port,
    )
    try:
        while True:
            result = bridge.detect()
            print(json.dumps(result), flush=True)
            if args.rate > 0:
                time.sleep(1.0 / args.rate)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.close()

if __name__ == "__main__":
    main()
