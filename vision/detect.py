import argparse
import json
import math
import os
import socket
import sys
import time
from collections import deque
from contextlib import ExitStack
from pathlib import Path

import cv2
import mss
import numpy as np

import config

_SDK_PY = os.path.join(config.N8RO_LENS_SDK_ROOT, "python")
_SDK_BIN = os.path.join(config.N8RO_LENS_SDK_ROOT, "bin")
if os.path.isdir(_SDK_PY) and _SDK_PY not in sys.path:
    sys.path.insert(0, _SDK_PY)
if os.path.isdir(_SDK_BIN):
    os.environ.setdefault("N8RO_LENS_SDK_BIN", _SDK_BIN)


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
    """Yedek kaynak: Sensor View penceresini ekran yakalama ile okur."""

    def __init__(self, region: dict):
        self._sct = mss.mss()
        self.region = dict(region)

    def grab_bgr(self) -> np.ndarray:
        raw = np.array(self._sct.grab(self.region))
        return cv2.cvtColor(raw, cv2.COLOR_BGRA2BGR)

    def select_region(self) -> None:
        full_mon = self._sct.monitors[1]
        full_img = cv2.cvtColor(np.array(self._sct.grab(full_mon)), cv2.COLOR_BGRA2BGR)
        roi = cv2.selectROI("Lens Bolgesini Sec (Enter)", full_img, showCrosshair=True)
        cv2.destroyWindow("Lens Bolgesini Sec (Enter)")
        rx, ry, rw, rh = roi
        if rw > 64 and rh > 64:
            self.region = {
                "left": int(full_mon["left"] + rx),
                "top": int(full_mon["top"] + ry),
                "width": int(rw),
                "height": int(rh),
            }
            print(f"[vision] Yeni yakalama bolgesi: {self.region}")

    def close(self) -> None:
        self._sct.close()


class LensSdkFrameSource:
    """N8RO Lens goruntu ureticisinden ROLE_CLIENT olarak dogrudan kare okur."""

    def __init__(self, connection: str | None, sensor_id: int):
        import n8ro_lens as lens

        self._lens = lens
        self.sensor_id = sensor_id
        self._stack = ExitStack()
        session = lens.Session.open(
            connection,
            "ardy-shooter-vision",
            role=lens.ROLE_CLIENT,
            timing=lens.TIMING_FREE_RUNNING,
        )
        self._session = self._stack.enter_context(session)
        self._session.frames_subscribe(self.sensor_id, 8)

    def grab_bgr(self) -> np.ndarray | None:
        latest = None
        while True:
            frame = self._session.frame_take(self.sensor_id)
            if frame is None:
                break
            latest = frame.copy()

        if latest is None or latest.display is None:
            return None

        arr = np.asarray(latest.display)
        if arr.dtype != np.uint8:
            arr = np.clip(arr, 0, 255).astype(np.uint8)
        if arr.ndim == 2:
            return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
        if arr.shape[2] == 1:
            return cv2.cvtColor(arr[:, :, 0], cv2.COLOR_GRAY2BGR)
        if arr.shape[2] == 3:
            return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        if arr.shape[2] == 4:
            return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
        return arr[:, :, :3].copy()

    def close(self) -> None:
        self._stack.close()


def create_source(args):
    if args.source == "sdk":
        try:
            src = LensSdkFrameSource(args.connection, args.sensor)
            conn_label = args.connection or "default-sharedMemory"
            print(f"[vision] Kaynak: Lens SDK ({conn_label}, sensor={args.sensor})")
            return src, "sdk"
        except Exception as exc:
            print(f"[vision] Lens SDK baglantisi basarisiz ({exc}); MSS yedegine geciliyor.")
    print("[vision] Kaynak: MSS ekran yakalama ('r' ile bolge sec)")
    return MssFrameSource(config.CAPTURE_REGION), "mss"


def main() -> None:
    parser = argparse.ArgumentParser(description="ARDY Shooter gorme hatti")
    parser.add_argument("--source", choices=("sdk", "mss"), default=config.DEFAULT_SOURCE)
    parser.add_argument("--connection", default=config.LENS_CONNECTION)
    parser.add_argument("--sensor", type=int, default=config.LENS_SENSOR_ID)
    args = parser.parse_args()

    hfov_deg = load_hfov_deg(config.SENSOR_FILE, config.HFOV_DEG)
    print(f"[vision] HFOV={hfov_deg:.1f} deg | UDP -> {config.PLUGIN_HOST}:{config.PLUGIN_PORT}")
    print("[vision] Cikis: pencere aktifken 'ESC' veya terminalde 'Ctrl+C'")

    hog = cv2.HOGDescriptor()
    hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    plugin_addr = (config.PLUGIN_HOST, config.PLUGIN_PORT)

    bearing_hist: deque[float] = deque(maxlen=config.SMOOTHING_WINDOW)
    range_hist: deque[float] = deque(maxlen=config.SMOOTHING_WINDOW)

    source, active_mode = create_source(args)
    min_period = 1.0 / max(config.SEND_RATE_HZ, 1.0)
    last_send = 0.0
    prev_t = time.perf_counter()
    last_wait_log = 0.0

    try:
        while True:
            frame = source.grab_bgr()
            if frame is None:
                now_wait = time.perf_counter()
                if now_wait - last_wait_log >= 2.0:
                    print(f"[vision] Lens SDK (sensor={args.sensor}) kare bekleniyor...")
                    last_wait_log = now_wait
                time.sleep(0.01)
                if (cv2.waitKey(1) & 0xFF) == 27:
                    break
                continue

            h, w = frame.shape[:2]
            if h < 64 or w < 64:
                continue

            f = (w / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)

            scale = 1.0
            detect_frame = frame
            if w > 960:
                scale = 960.0 / w
                detect_frame = cv2.resize(frame, (int(w * scale), int(h * scale)))

            clean = cv2.GaussianBlur(detect_frame, (5, 5), 0)
            boxes, weights = hog.detectMultiScale(clean, winStride=(8, 8), padding=(8, 8), scale=1.05)
            weights = np.ravel(weights)
            if len(boxes) == 0 or float(np.max(weights)) < config.MIN_CONFIDENCE:
                hsv = cv2.cvtColor(clean, cv2.COLOR_BGR2HSV)
                mask = cv2.inRange(hsv, (0, 0, 200), (180, 32, 255))
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
                cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                dh, dw = clean.shape[:2]
                cand = []
                for c in cnts:
                    cx, cy, cw, ch = cv2.boundingRect(c)
                    ar = ch / float(max(cw, 1))
                    area = cv2.contourArea(c)
                    fill = area / float(max(cw * ch, 1))
                    if ch >= int(dh * 0.16) and cw >= 12 and cw <= int(dw * 0.45) and ch <= int(dh * 0.90) and 1.0 <= ar <= 6.5 and 0.18 <= fill <= 0.85 and not (cy <= 3 and ch < int(dh * 0.75)):
                        cand.append((area, (cx, cy, cw, ch)))
                if cand:
                    cand.sort(reverse=True)
                    boxes = [cand[0][1]]
                    weights = np.array([0.85], dtype=float)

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
                f"ARDY Shooter [{active_mode.upper()}] | {status} | {fps:.1f} FPS",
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
            if key in (ord("n"), ord("N")):
                sock.sendto(json.dumps({"command": "start", "roundSeconds": 300}).encode("utf-8"), plugin_addr)
                print("[CONTROL] Yeni tur (start) gonderildi.")
            if key in (ord("x"), ord("X")):
                sock.sendto(json.dumps({"command": "stop"}).encode("utf-8"), plugin_addr)
                print("[CONTROL] Tur durduruldu (stop).")
            if key == ord("r") and active_mode == "mss":
                source.select_region()
    except KeyboardInterrupt:
        pass
    finally:
        source.close()
        sock.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
