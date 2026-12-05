"""Fire detection only, live on the robot's USB webcam (Raspberry Pi), with recording.

Same fire detector as victim_fire_demo.py (colour + flicker heuristic, confirmed by 3 hits out of the
last 6 checks at 5 Hz), without the pose network, so it needs only OpenCV + numpy.
  * annotated frames recorded to ~/recordings/fire_<date>.avi (MJPEG),
  * live view at http://<pi-ip>:8090/  (any browser on the same Wi-Fi).
Run:  python fire_cam.py [device] [--no-rec]          Stop: Ctrl+C or  pkill -INT -f fire_cam.py
"""
import os
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

DEV = next((a for a in sys.argv[1:] if not a.startswith("--")), "/dev/video0")
W_CAP, H_CAP, FPS = 1280, 720, 30
FIRE_W = 320
FIRE_HEURISTIC_DT = 0.2
FIRE_MIN_AREA = 0.0015
FIRE_CONFIRM_HEUR = (3, 6)
PORT = 8090


class Hysteresis:
    def __init__(self, need, window):
        self.need, self.h, self.last = need, deque(maxlen=window), []

    def update(self, boxes):
        self.h.append(bool(boxes))
        if boxes:
            self.last = list(boxes)
        return list(self.last) if sum(self.h) >= self.need else []


def fire_heuristic(frame, state):
    """Cheap colour + flicker fire detector on a FIRE_W-wide copy (same as victim_fire_demo.py)."""
    H, W = frame.shape[:2]
    k = FIRE_W / W
    small = cv2.resize(frame, (FIRE_W, max(2, int(H * k))), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    Y, Cr, Cb = [c.astype(np.int16) for c in cv2.split(cv2.cvtColor(small, cv2.COLOR_BGR2YCrCb))]
    warm = cv2.inRange(hsv, (0, 130, 170), (35, 255, 255))
    chroma = ((Cr > 168) & ((Cr - Cb) > 100) & (Y > 100)).astype(np.uint8) * 255
    flame = cv2.bitwise_and(warm, chroma)
    core = cv2.inRange(hsv, (0, 0, 235), (179, 90, 255))
    near = cv2.dilate(flame, np.ones((7, 7), np.uint8))
    mask = cv2.bitwise_or(flame, cv2.bitwise_and(core, near))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    area = mask.mean() / 255.0
    flicker = 0.0 if state.get("prev") is None else cv2.absdiff(mask, state["prev"]).mean() / 255.0
    state["prev"] = mask
    state["area"] = area
    if not (area > FIRE_MIN_AREA and flicker > 0.0003):
        return []
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return []
    x, y, w, h = cv2.boundingRect(max(contours, key=cv2.contourArea))
    return [(int(x / k), int(y / k), int((x + w) / k), int((y + h) / k), "fire")]


latest = {"jpg": None}
cond = threading.Condition()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path == "/":
            body = b'<html><body style="margin:0;background:#000"><img src="/stream" style="width:100%"></body></html>'
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                with cond:
                    cond.wait(timeout=5)
                    jpg = latest["jpg"]
                if jpg is not None:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass


def draw(frame, boxes, fps):
    H, W = frame.shape[:2]
    cv2.rectangle(frame, (0, 0), (W, 34), (20, 20, 20), -1)
    cv2.putText(frame, "WRITER CAMERA  |  FIRE DETECTION (colour + flicker)", (12, 23),
                cv2.FONT_HERSHEY_DUPLEX, 0.6, (235, 235, 235), 1, cv2.LINE_AA)
    cv2.putText(frame, f"{fps:4.1f} fps", (W - 110, 23), cv2.FONT_HERSHEY_DUPLEX, 0.6, (235, 235, 235), 1, cv2.LINE_AA)
    for x1, y1, x2, y2, _ in boxes:
        col = (0, 90, 255)
        cv2.rectangle(frame, (x1, y1), (x2, y2), col, 3, cv2.LINE_AA)
        t = "FIRE"
        (w, h), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_DUPLEX, 0.7, 1)
        y0 = max(36, y1 - h - 12)
        cv2.rectangle(frame, (x1, y0), (x1 + w + 14, y0 + h + 12), col, -1)
        cv2.putText(frame, t, (x1 + 7, y0 + h + 5), cv2.FONT_HERSHEY_DUPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
    if boxes:
        msg = "EVENT: FIRE DETECTED"
        (w, h), _ = cv2.getTextSize(msg, cv2.FONT_HERSHEY_DUPLEX, 0.9, 2)
        cv2.rectangle(frame, (W // 2 - w // 2 - 16, H - 70), (W // 2 + w // 2 + 16, H - 48 + h), (0, 90, 255), -1)
        cv2.putText(frame, msg, (W // 2 - w // 2, H - 60 + h), cv2.FONT_HERSHEY_DUPLEX, 0.9, (255, 255, 255), 2, cv2.LINE_AA)


def main():
    cap = cv2.VideoCapture(DEV, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W_CAP)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H_CAP)
    cap.set(cv2.CAP_PROP_FPS, FPS)
    if not cap.isOpened():
        sys.exit(f"cannot open {DEV} (is another program using the camera?)")
    ok, frame = cap.read()
    if not ok:
        sys.exit("camera gives no frames")
    H, W = frame.shape[:2]
    writer = None
    if "--no-rec" not in sys.argv:
        os.makedirs(os.path.expanduser("~/recordings"), exist_ok=True)
        path = os.path.expanduser(time.strftime("~/recordings/fire_%Y%m%d_%H%M%S.avi"))
        writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 15, (W, H))
        print("recording ->", path, flush=True)
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"live view on port {PORT}", flush=True)

    hyst, state, boxes, last_heur = Hysteresis(*FIRE_CONFIRM_HEUR), {}, [], 0.0
    t_prev, fps, next_rec, was_fire = time.time(), 0.0, 0.0, False
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            now = time.time()
            if now - last_heur >= FIRE_HEURISTIC_DT:
                last_heur = now
                boxes = hyst.update(fire_heuristic(frame, state))
                if bool(boxes) != was_fire:
                    was_fire = bool(boxes)
                    print(time.strftime("%H:%M:%S"), "FIRE DETECTED" if boxes else "fire gone", flush=True)
            fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-3)
            t_prev = now
            draw(frame, boxes, fps)
            if writer is not None and now >= next_rec:            # recorded at a steady 15 fps
                next_rec = max(next_rec + 1 / 15, now - 0.2)
                writer.write(frame)
            ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
            with cond:
                latest["jpg"] = jpg.tobytes()
                cond.notify_all()
    except KeyboardInterrupt:
        pass
    finally:
        if writer is not None:
            writer.release()
        cap.release()
        print("stopped", flush=True)


if __name__ == "__main__":
    main()
