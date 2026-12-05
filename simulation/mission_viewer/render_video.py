"""Render the 40 s mission (LivingMap2(40sec).exe) to a clean 1080p / 30 fps MP4, frame by frame.

The .exe is a .NET wrapper around one self-contained HTML page (three.js). Screen-recording it gave
~10 fps and interpolation glitches, so instead:
  1. extract the page from the .exe and fix the old hardware labels (RPLIDAR, L298N, 2S),
  2. open it in Edge (Playwright) with a time shim: performance.now / Date.now only advance and
     requestAnimationFrame callbacks only run when the script steps them (one step per video frame),
  3. advance exactly 1/30 s, screenshot, repeat; every frame is rendered completely, however slow
     the laptop is.
Run:  python render_video.py [--test]      Out: demo_mission_40s.mp4 (needs playwright, av, Edge)
"""
import io
import os
import sys
import time
from fractions import Fraction

import av
import numpy as np
from PIL import Image
from playwright.sync_api import sync_playwright

HERE = os.path.dirname(os.path.abspath(__file__))
EXE = os.path.join(HERE, "LivingMap_40s.exe")
HTML = os.path.join(HERE, "mission_page.html")
OUT = os.path.join(HERE, "demo_mission_40s.mp4")
W, H, FPS = 1920, 1080, 30
CROP = (66, 1014, 2, 1918)   # y0, y1, x0, x1: the page letterboxes the scene with black bands
TAIL_S = 3.0          # keep the end card this long
MAX_S = 60.0
TEST = "--test" in sys.argv

SHIM = """
(() => {
  let T = 0; const base = Date.now(); let q = [], id = 0;
  performance.now = () => T;
  Date.now = () => base + T;
  window.requestAnimationFrame = cb => { q.push([++id, cb]); return id; };
  window.cancelAnimationFrame = k => { q = q.filter(e => e[0] !== k); };
  window.__step = ms => { T += ms; const run = q; q = []; run.forEach(e => { try { e[1](T); } catch (err) { console.error(err); } }); return T; };
})();
"""

FIXES = [
    ('"RPLIDAR A1 → Raspberry Pi 4 (SLAM) → UART → ESP32 → tracks, kit drum (6 kits), ball lane (2 AFO balls)"',
     '"YDLIDAR G4 → Raspberry Pi 4 (SLAM) → ESP32 → 2 × BTS7960 → tracks, kit drum (6 kits), ball lane (2 AFO balls), flame sensor"'),
    ('lidar: "RPLIDAR A1", mq2:', 'lidar: "YDLIDAR G4", mq2:'),
    ('l298n1: "L298N · tracks", bat: "2S battery"', 'l298n1: "2 × BTS7960 · tracks", bat: "3S battery"'),
]


def extract_page():
    b = open(EXE, "rb").read()
    i = b.lower().find(b"<!doctype")
    j = b.find(b"</html>", i) + len(b"</html>")
    html = b[i:j].decode("utf-8")
    for old, new in FIXES:
        n = html.count(old)
        print(("fixed " if n else "NOT FOUND ") + old[:50], n)
        html = html.replace(old, new)
    os.makedirs(os.path.dirname(HTML), exist_ok=True)
    open(HTML, "w", encoding="utf-8").write(html)


def main():
    extract_page()
    with sync_playwright() as p:
        br = p.chromium.launch(channel="msedge", headless=True, args=[
            "--use-angle=d3d11", "--enable-gpu", "--ignore-gpu-blocklist", "--enable-gpu-rasterization",
            "--disable-background-timer-throttling", "--disable-renderer-backgrounding"])
        pg = br.new_page(viewport={"width": W, "height": H}, device_scale_factor=1)
        pg.on("console", lambda m: m.type == "error" and print("console:", m.text[:200]))
        pg.add_init_script(SHIM)
        pg.goto("file:///" + HTML.replace("\\", "/"))
        pg.wait_for_load_state("load")
        gpu = pg.evaluate("""() => { const g = document.createElement('canvas').getContext('webgl2');
            const e = g && g.getExtension('WEBGL_debug_renderer_info');
            return e ? g.getParameter(e.UNMASKED_RENDERER_WEBGL) : 'unknown'; }""")
        print("GPU:", gpu)
        pg.wait_for_timeout(1500)
        for _ in range(60):                          # scene setup, idle shot settles
            pg.evaluate("() => __step(50)")
        pg.evaluate("() => document.querySelector('#playBtn').click()")

        cont = av.open(OUT if not TEST else OUT.replace(".mp4", "_test.mp4"), "w")
        st = cont.add_stream("libx264", rate=FPS)
        st.width, st.height, st.pix_fmt = CROP[3] - CROP[2], CROP[1] - CROP[0], "yuv420p"
        st.options = {"crf": "16", "preset": "slow", "tune": "animation"}
        n, end_at, t0 = 0, None, time.time()
        step = 1000.0 / FPS
        while True:
            pg.evaluate(f"() => __step({step})")
            img = Image.open(io.BytesIO(pg.screenshot(type="png")))
            a = np.asarray(img.convert("RGB"))[CROP[0]:CROP[1], CROP[2]:CROP[3]]
            fr = av.VideoFrame.from_ndarray(np.ascontiguousarray(a), format="rgb24")
            fr.pts = n
            fr.time_base = Fraction(1, FPS)
            for pk in st.encode(fr):
                cont.mux(pk)
            n += 1
            t = n / FPS
            if end_at is None and pg.evaluate("() => { const e = document.querySelector('#endCard'); return !!e && !e.hidden; }"):
                end_at = t
                print(f"end card at {t:.1f} s")
            if (end_at is not None and t >= end_at + TAIL_S) or t >= MAX_S or (TEST and n >= 90):
                break
            if n % 60 == 0:
                print(f"{t:5.1f} s video, {n / (time.time() - t0):.1f} frames/s rendering", flush=True)
        for pk in st.encode():
            cont.mux(pk)
        cont.close()
        if TEST:
            img.save(os.path.join(HERE, "render_test.png"))
        br.close()
    print("wrote", n, "frames,", round(n / FPS, 1), "s")


if __name__ == "__main__":
    main()
