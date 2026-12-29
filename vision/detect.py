import json
import math
import socket
import time
from collections import deque
from pathlib import Path

import cv2
import mss
import numpy as np

import config


def load_hfov_deg(sensor_file: str, default_hfov: float) -> float:
    path = Path(sensor_file)
    if not path.exists():
        return default_hfov
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        for key in ("hfovDeg", "horizontalFovDeg", "fovHorizontalDeg", "hfov", "fov"):
            val = data.get(key)
            if isinstance(val, (int, float)) and 10.0 <= float(val) <= 170.0:
                return float(val)
    except Exception:
        pass
    return default_hfov


class MssFrameSource:
    """Lens SDK entegre edilene kadar Sensor View penceresini ekran yakalama ile okur."""

    def __init__(self, region: dict):
        self._sct = mss.mss()
        self.region = dict(region)

    def grab_bgr(self) -> np.ndarray:
        raw = np.array(self._sct.grab(self.region))
        return cv2.cvtColor(raw, cv2.COLOR_BGRA2BGR)

    def close(self) -> None:
        self._sct.close()


def main() -> None:
    hfov_deg = load_hfov_deg(config.SENSOR_FILE, config.HFOV_DEG)
    print(f"[vision] HFOV={hfov_deg:.1f} deg | UDP -> {config.PLUGIN_HOST}:{config.PLUGIN_PORT}")
    print("[vision] Kontroller: 'r' = yakalama bolgesi sec, 'ESC' = cikis")

    hog = cv2.HOGDescriptor()
    hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    plugin_addr = (config.PLUGIN_HOST, config.PLUGIN_PORT)

    bearing_hist: deque[float] = deque(maxlen=config.SMOOTHING_WINDOW)
    range_hist: deque[float] = deque(maxlen=config.SMOOTHING_WINDOW)

    source = MssFrameSource(config.CAPTURE_REGION)
    min_period = 1.0 / max(config.SEND_RATE_HZ, 1.0)
    last_send = 0.0
    prev_t = time.perf_counter()

    try:
        while True:
            frame = source.grab_bgr()
            h, w = frame.shape[:2]
            if h < 64 or w < 64:
                continue

            f = (w / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)

            scale = 1.0
            detect_frame = frame
            if w > 960:
                scale = 960.0 / w
                detect_frame = cv2.resize(frame, (int(w * scale), int(h * scale)))

            boxes, weights = hog.detectMultiScale(
                detect_frame,
                winStride=(8, 8),
                padding=(8, 8),
                scale=1.05,
            )
            weights = np.ravel(weights)

            now_wall = time.time()
            msg = {"seen": False, "timestamp": now_wall}

            aim_half_px = int(f * math.tan(math.radians(config.AIM_TOLERANCE_DEG)))
            cx_mid = w // 2
            cv2.line(frame, (cx_mid - aim_half_px, 0), (cx_mid - aim_half_px, h), (80, 180, 80), 1)
            cv2.line(frame, (cx_mid + aim_half_px, 0), (cx_mid + aim_half_px, h), (80, 180, 80), 1)
            cv2.line(frame, (cx_mid, h // 2 - 12), (cx_mid, h // 2 + 12), (0, 255, 0), 1)

            best_idx = None
            if len(boxes) > 0:
                idx = int(np.argmax(weights))
                if float(weights[idx]) >= config.MIN_CONFIDENCE:
                    best_idx = idx

            if best_idx is not None:
                x, y, bw, bh = boxes[best_idx]
                x, y, bw, bh = (
                    int(x / scale),
                    int(y / scale),
                    max(1, int(bw / scale)),
                    max(1, int(bh / scale)),
                )
                conf = float(weights[best_idx])

                raw_bearing = math.degrees(math.atan(((x + bw / 2.0) - (w / 2.0)) / f))
                raw_range = (f * config.TARGET_H_M) / float(bh)

                bearing_hist.append(raw_bearing)
                range_hist.append(raw_range)

                avg_bearing = sum(bearing_hist) / len(bearing_hist)
                avg_range = sum(range_hist) / len(range_hist)

                in_fire_zone = (
                    abs(avg_bearing) <= config.AIM_TOLERANCE_DEG
                    and avg_range <= config.MAX_FIRE_RANGE_M
                )
                box_color = (0, 255, 0) if in_fire_zone else (0, 0, 255)
                cv2.rectangle(frame, (x, y), (x + bw, y + bh), box_color, 2)
                label = f"TARGET {avg_range:.1f}m | {avg_bearing:+.1f}deg | c={conf:.2f}"
                if in_fire_zone:
                    label += " [FIRE]"
                cv2.putText(
                    frame,
                    label,
                    (x, max(24, y - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    box_color,
                    2,
                )

                msg.update(
                    seen=True,
                    bearingDeg=round(avg_bearing, 3),
                    rangeM=round(avg_range, 3),
                    confidence=round(conf, 3),
                )
            else:
                bearing_hist.clear()
                range_hist.clear()

            now_perf = time.perf_counter()
            if (now_perf - last_send) >= min_period:
                sock.sendto(json.dumps(msg).encode("utf-8"), plugin_addr)
                last_send = now_perf

            fps = 1.0 / max(now_perf - prev_t, 1e-6)
            prev_t = now_perf
            status = "SEEN" if msg["seen"] else "SEARCHING"
            cv2.putText(
                frame,
                f"ARDY Shooter | {status} | {fps:.1f} FPS",
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (255, 255, 255),
                2,
            )

            cv2.imshow("ARDY Shooter - Tespit", frame)
            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                break
            if key == ord("r"):
                full_mon = source._sct.monitors[1]
                full_img = cv2.cvtColor(np.array(source._sct.grab(full_mon)), cv2.COLOR_BGRA2BGR)
                roi = cv2.selectROI("Lens Bolgesini Sec (Enter)", full_img, showCrosshair=True)
                cv2.destroyWindow("Lens Bolgesini Sec (Enter)")
                rx, ry, rw, rh = roi
                if rw > 64 and rh > 64:
                    source.region = {
                        "left": int(full_mon["left"] + rx),
                        "top": int(full_mon["top"] + ry),
                        "width": int(rw),
                        "height": int(rh),
                    }
                    print(f"[vision] Yeni yakalama bolgesi: {source.region}")
    finally:
        source.close()
        sock.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()