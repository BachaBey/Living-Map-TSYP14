#!/usr/bin/env python3
"""Phone remote for the Writer: live webcam, hold-to-drive buttons, speed, beacon drop, recording.

Runs on the Pi host (Python standard library only + ffmpeg). Open http://<pi-ip>:8080 on a phone on the
same Wi-Fi. Drive commands go over UDP to udp_teleop.py in the ROS container (start_remote.sh starts both).
The webcam is read by one ffmpeg process (MJPEG copied, no re-encoding); while REC is on the same
stream is also written to ~/recordings/cam_<date>.mkv.
"""
import json
import signal
import os
import socket
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = int(os.environ.get('REMOTE_PORT', 8080))
DEV = os.environ.get('CAM_DEV', '/dev/video0')
SIZE = os.environ.get('CAM_SIZE', '1280x720')
FPS = os.environ.get('CAM_FPS', '30')
REC_DIR = os.path.expanduser('~/recordings')
UDP = ('127.0.0.1', 5006)

udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


class Camera:
    def __init__(self):
        self.frame = None
        self.seq = 0
        self.cond = threading.Condition()
        self.proc = None
        self.rec_file = None
        self.rec_start = None
        self.lock = threading.Lock()
        self.error = ''

    def start(self, record=False):
        with self.lock:
            self._stop_proc()
            cmd = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin',
                   '-f', 'v4l2', '-input_format', 'mjpeg', '-video_size', SIZE, '-framerate', FPS, '-i', DEV,
                   '-map', '0:v', '-c', 'copy', '-f', 'mjpeg', 'pipe:1']
            self.rec_file = None
            if record:
                os.makedirs(REC_DIR, exist_ok=True)
                self.rec_file = os.path.join(REC_DIR, time.strftime('cam_%Y%m%d_%H%M%S.mkv'))
                cmd += ['-map', '0:v', '-c', 'copy', self.rec_file]
                self.rec_start = time.time()
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
            threading.Thread(target=self._err, args=(self.proc,), daemon=True).start()

    def _stop_proc(self):
        p = self.proc
        self.proc = None
        if p and p.poll() is None:
            p.send_signal(2)                     # SIGINT: ffmpeg closes the recording properly
            try:
                p.wait(timeout=4)
            except subprocess.TimeoutExpired:
                p.kill()

    def stop(self):
        with self.lock:
            self._stop_proc()

    def _err(self, p):
        for line in p.stderr:
            self.error = line.decode(errors='ignore').strip()
            print('ffmpeg:', self.error, flush=True)

    def _read(self, p):
        buf = b''
        while self.proc is p:
            chunk = p.stdout.read(65536)
            if not chunk:
                break
            buf += chunk
            while True:
                a = buf.find(b'\xff\xd8')
                b = buf.find(b'\xff\xd9', a + 2) if a >= 0 else -1
                if a < 0 or b < 0:
                    if a > 0:
                        buf = buf[a:]
                    break
                jpg, buf = buf[a:b + 2], buf[b + 2:]
                with self.cond:
                    self.frame, self.seq = jpg, self.seq + 1
                    self.cond.notify_all()
        # the camera stopped on its own (unplugged): try again after a pause
        if self.proc is p:
            time.sleep(2)
            if self.proc is p:
                self.start(record=self.rec_file is not None)


cam = Camera()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype='application/json'):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def _state(self):
        return json.dumps({'rec': cam.rec_file is not None,
                           'rec_file': os.path.basename(cam.rec_file) if cam.rec_file else None,
                           'rec_s': round(time.time() - cam.rec_start) if cam.rec_file else 0,
                           'cam_error': cam.error if cam.frame is None else ''}).encode()

    def do_GET(self):
        path = urlparse(self.path).path
        if path == '/':
            with open(os.path.join(HERE, 'index.html'), 'rb') as f:
                self._send(200, f.read(), 'text/html; charset=utf-8')
        elif path == '/state':
            self._send(200, self._state())
        elif path == '/stream':
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            seen, last_sent = -1, 0.0
            try:
                while True:
                    with cam.cond:
                        cam.cond.wait_for(lambda: cam.seq != seen, timeout=5)
                        jpg, seen = cam.frame, cam.seq
                    if jpg is None:
                        continue
                    if time.time() - last_sent < 1 / 15:      # phone view: 15 fps is plenty
                        continue
                    last_sent = time.time()
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self._send(404, b'{}')

    def do_POST(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path == '/cmd':
            try:
                vx, wz = float(q.get('vx', 0)), float(q.get('wz', 0))
            except ValueError:
                vx = wz = 0.0
            udp.sendto(f'V {vx:.3f} {wz:.3f}'.encode(), UDP)
            self._send(200, b'{}')
        elif u.path == '/stop':
            udp.sendto(b'S', UDP)
            self._send(200, b'{}')
        elif u.path == '/beacon':
            udp.sendto(b'B', UDP)
            self._send(200, b'{}')
        elif u.path == '/rec':
            cam.start(record=q.get('on') == '1')
            time.sleep(0.5)
            self._send(200, self._state())
        else:
            self._send(404, b'{}')


def main():
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    cam.start(record=os.environ.get('REC_AT_START', '1') == '1')
    srv = ThreadingHTTPServer(('0.0.0.0', PORT), Handler)
    srv.daemon_threads = True
    print(f'phone remote on port {PORT}', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        udp.sendto(b'S', UDP)
        cam.stop()


if __name__ == '__main__':
    main()
