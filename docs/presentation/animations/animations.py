"""Animated clips for the pitch deck (Manim Community). Colours and font match build_deck.py.

Run:  python animations.py            -> media/anim_deposit.mp4, anim_mesh.mp4, anim_translate.mp4
      python animations.py mesh       -> only one clip (deposit | mesh | translate)
"""
import os
import sys

import numpy as np
from manim import (DOWN, LEFT, ORIGIN, PI, RIGHT, UP, Arrow, Circle, Create, DashedLine, Dot, FadeIn, FadeOut,
                   GrowFromCenter, Line, MoveAlongPath, RoundedRectangle, Scene, Square, Text, Transform,
                   ValueTracker, VGroup, always_redraw, linear, rate_functions, tempconfig, Rotate, Indicate)

HERE = os.path.dirname(os.path.abspath(__file__))
BG = "#1B1C21"        # PANEL colour of the deck: the clip sits inside a panel
EDGE = "#36373F"
RED = "#D62828"
GOLD = "#F2B705"
WHITE = "#F5F3EE"
MUTED = "#9C9EA6"
DIM = "#5A5C64"
GREEN = "#2EB86B"
BLUE = "#3D9BE9"
FONT = "Montserrat"


def T(s, size=28, color=WHITE, weight="NORMAL"):
    # Montserrat has no Greek letters: use Segoe UI for text with psi
    return Text(s, font="Segoe UI" if "ψ" in s else FONT, font_size=size, color=color, weight=weight)


def ring(center, color, r=0.25):
    return Circle(radius=r, color=color, stroke_width=3).move_to(center)


def pulse(scene, center, color, r_end=1.6, t=0.6):
    c = Circle(radius=0.2, color=color, stroke_width=4).move_to(center)
    scene.add(c)
    scene.play(c.animate.scale(r_end / 0.2).set_stroke(opacity=0), run_time=t, rate_func=rate_functions.ease_out_sine)
    scene.remove(c)


# ------------------------------------------------------------------ 1. deposition
class Deposit(Scene):
    """Writer drives away from the PEB, the signal of the last beacon fades, a beacon drops at -80 dBm,
    then a victim: an event beacon on the spot."""

    def construct(self):
        fw, fh = self.camera.frame_width, self.camera.frame_height
        # corridor with a corner
        y0 = -0.6
        walls = VGroup(Line([-6.6, y0 + 1.1, 0], [3.2, y0 + 1.1, 0]), Line([-6.6, y0 - 1.1, 0], [5.4, y0 - 1.1, 0]),
                       Line([3.2, y0 + 1.1, 0], [3.2, 3.2, 0]), Line([5.4, y0 - 1.1, 0], [5.4, 3.2, 0]))
        walls.set_stroke(DIM, 6)
        self.add(walls)
        peb = VGroup(Square(0.55, color=WHITE, fill_color=WHITE, fill_opacity=1), ).move_to([-6.0, y0, 0])
        peb_t = T("PEB", 20, MUTED).next_to(peb, DOWN, buff=0.2)
        self.add(peb, peb_t)

        # signal gauge (top left)
        rssi = ValueTracker(-45)
        gx, gy, gw = -6.4, 3.1, 6.0
        g_bg = RoundedRectangle(width=gw, height=0.32, corner_radius=0.16, color=EDGE, fill_color="#24252C",
                                fill_opacity=1, stroke_width=0).move_to([gx + gw / 2, gy, 0])
        g_lab = T("signal of the last beacon", 20, GOLD).next_to(g_bg, UP, buff=0.15).align_to(g_bg, LEFT)

        def frac():
            return float(np.clip((rssi.get_value() + 95) / 55, 0.02, 1))

        def bar():
            v = rssi.get_value()
            col = GREEN if v > -70 else GOLD if v > -80 else RED
            return RoundedRectangle(width=gw * frac(), height=0.32, corner_radius=0.16, stroke_width=0,
                                    fill_color=col, fill_opacity=1).move_to([gx + gw * frac() / 2, gy, 0])

        g_bar = always_redraw(bar)
        g_val = always_redraw(lambda: T(f"{rssi.get_value():.0f} dBm", 24, WHITE, "BOLD").move_to([gx + gw + 1.0, gy, 0]))
        thr = DashedLine([gx + gw * 15 / 55, gy - 0.32, 0], [gx + gw * 15 / 55, gy + 0.32, 0], color=RED, stroke_width=3)
        thr_t = T("−80", 18, RED).next_to(thr, DOWN, buff=0.08)
        self.add(g_bg, g_lab, g_bar, g_val, thr, thr_t)

        cap = T("Signal fading → drop a connectivity beacon", 26, WHITE).move_to([0, -fh / 2 + 0.55, 0])

        writer = RoundedRectangle(width=0.8, height=0.6, corner_radius=0.12, color=RED, fill_color=RED,
                                  fill_opacity=1).move_to([-5.2, y0, 0])
        self.add(writer)
        self.play(FadeIn(cap), run_time=0.4)
        # drive, signal fades
        self.play(writer.animate.move_to([-0.6, y0, 0]), rssi.animate.set_value(-81), run_time=2.6, rate_func=linear)
        b1 = Circle(radius=0.22, color=GOLD, fill_color=GOLD, fill_opacity=1).move_to(writer.get_center() + LEFT * 0.7)
        self.play(GrowFromCenter(b1), run_time=0.35)
        b1_t = T("B1", 20, GOLD).next_to(b1, DOWN, buff=0.2)
        self.add(b1_t)
        pulse(self, b1.get_center(), GOLD)
        self.play(rssi.animate.set_value(-44), run_time=0.4)

        # corner, victim
        victim = VGroup(Circle(radius=0.32, color=GREEN, fill_color=GREEN, fill_opacity=1),
                        T("V", 22, "#111215", "BOLD")).move_to([4.3, 2.3, 0])
        cap2 = T("Victim found → event beacon on the spot", 26, WHITE).move_to(cap)
        self.play(writer.animate.move_to([4.3, y0, 0]), rssi.animate.set_value(-62), run_time=1.5, rate_func=linear)
        self.play(Rotate(writer, PI / 2), run_time=0.35)
        self.play(FadeIn(victim, scale=0.5), Transform(cap, cap2), run_time=0.4)
        self.play(writer.animate.move_to([4.3, 1.4, 0]), rssi.animate.set_value(-66), run_time=0.8, rate_func=linear)
        b2 = Circle(radius=0.22, color=GREEN, fill_color=GREEN, fill_opacity=1).move_to(writer.get_center() + DOWN * 0.65)
        self.play(GrowFromCenter(b2), run_time=0.35)
        b2_t = T("B2 · victim", 20, GREEN).next_to(b2, RIGHT, buff=1.0)
        self.add(b2_t)
        pulse(self, b2.get_center(), GREEN)
        trail = VGroup(DashedLine(peb.get_center(), b1.get_center(), color=GOLD, stroke_width=3),
                       DashedLine(b1.get_center(), [4.3, y0, 0], color=GOLD, stroke_width=3),
                       DashedLine([4.3, y0, 0], b2.get_center(), color=GOLD, stroke_width=3))
        cap3 = T("Each beacon stores the path from the one before", 26, GOLD).move_to(cap)
        self.play(Create(trail), Transform(cap, cap3), run_time=1.0)
        self.wait(1.2)


# ------------------------------------------------------------------ 2. mesh flooding
class Mesh(Scene):
    """A frame floods from the Writer to PEB-Inside; duplicates are dropped; the GO order floods back."""

    def construct(self):
        fh = self.camera.frame_height
        xs = [-9.8, -5.0, -0.2, 4.6, 9.4]
        names = ["PEB-Inside", "beacon 1", "beacon 2", "beacon 3", "Writer"]
        cols = [WHITE, GOLD, GOLD, GOLD, RED]
        y = 0.35
        nodes = []
        for x, n, c in zip(xs, names, cols):
            d = Dot([x, y, 0], radius=0.32, color=c)
            lab = T(n, 24, MUTED).next_to(d, DOWN, buff=0.35)
            self.add(d, lab)
            nodes.append(d)
        for a, b in zip(xs[:-1], xs[1:]):
            self.add(DashedLine([a + 0.5, y, 0], [b - 0.5, y, 0], color=EDGE, stroke_width=3))
        cap = T("Event frame floods toward the entrance", 26, WHITE).move_to([0, fh / 2 - 0.55, 0])
        self.play(FadeIn(cap), run_time=0.3)

        def packet(color, txt):
            box = RoundedRectangle(width=1.5, height=0.55, corner_radius=0.1, stroke_width=0, fill_color=color,
                                   fill_opacity=1)
            return VGroup(box, T(txt, 20, "#111215", "BOLD")).move_to([0, y + 0.95, 0])

        ttl = 8
        for i in range(4, 0, -1):          # hop from node i to node i-1 (and back toward i+1: duplicate)
            src, dst = nodes[i], nodes[i - 1]
            p = packet(BLUE, f"TTL {ttl}").move_to(src.get_center() + UP * 0.95)
            pulse_c = Circle(radius=0.3, color=BLUE, stroke_width=4).move_to(src)
            self.add(p, pulse_c)
            anims = [p.animate.move_to(dst.get_center() + UP * 0.95),
                     pulse_c.animate.scale(8).set_stroke(opacity=0)]
            dup = None
            if i < 4:                       # the rebroadcast also reaches the node behind: already seen
                dup = packet(BLUE, f"TTL {ttl}").move_to(src.get_center() + UP * 0.95)
                self.add(dup)
                anims.append(dup.animate.move_to(nodes[i + 1].get_center() + UP * 0.95).set_opacity(0.6))
            self.play(*anims, run_time=0.75, rate_func=rate_functions.ease_in_out_sine)
            self.remove(pulse_c, p)
            if dup is not None:
                x_mark = T("seen → drop", 20, RED, "BOLD").move_to(dup)
                self.play(Transform(dup, x_mark), run_time=0.25)
                self.play(FadeOut(dup), run_time=0.2)
            ttl -= 1
        self.play(Indicate(nodes[0], color=WHITE, scale_factor=1.5), run_time=0.5)
        cap2 = T("…stored by PEB-Inside, up the cable to the Command Post", 26, WHITE).move_to(cap)
        self.play(Transform(cap, cap2), run_time=0.4)
        self.wait(0.6)
        cap3 = T("GO order floods back the same way", 26, GREEN).move_to(cap)
        self.play(Transform(cap, cap3), run_time=0.4)
        go = packet(GREEN, "GO").move_to(nodes[0].get_center() + UP * 0.95)
        self.add(go)
        self.play(go.animate.move_to(nodes[4].get_center() + UP * 0.95), run_time=1.8, rate_func=linear)
        self.play(Indicate(nodes[4], color=RED, scale_factor=1.5), run_time=0.5)
        self.wait(0.8)


# ------------------------------------------------------------------ 3. frame translation
class Translate(Scene):
    """(a) chain FORWARD/TURN steps from PEB (0,0); (b) rotate by psi to East/North; (c) GPS coordinates."""

    def construct(self):
        fw, fh = self.camera.frame_width, self.camera.frame_height
        # stage a: local frame
        head_a = T("a · chain the steps from PEB-Inside (0, 0)", 26, GOLD).move_to([0, fh / 2 - 0.5, 0])
        self.play(FadeIn(head_a), run_time=0.3)
        o = np.array([-5.0, -2.9, 0])
        s = 1.0
        pts = [o, o + RIGHT * 3 * s, o + RIGHT * 3 * s + UP * 2.5 * s, o + RIGHT * 6 * s + UP * 2.5 * s]
        steps = ["FORWARD 300 cm", "TURN +90° · FORWARD 250 cm", "TURN −90° · FORWARD 300 cm"]
        world = VGroup()
        peb = Square(0.4, color=WHITE, fill_color=WHITE, fill_opacity=1).move_to(o)
        world.add(peb)
        ax_x = Arrow(o, o + RIGHT * 1.6, color=MUTED, buff=0, stroke_width=3)
        ax_y = Arrow(o, o + UP * 1.6, color=MUTED, buff=0, stroke_width=3)
        ax_l = VGroup(T("x", 22, MUTED).next_to(ax_x, DOWN, buff=0.1), T("y", 22, MUTED).next_to(ax_y, LEFT, buff=0.1))
        world.add(ax_x, ax_y, ax_l)
        self.play(FadeIn(world), run_time=0.4)
        step_t = T("", 24)
        for k in range(3):
            seg = Line(pts[k], pts[k + 1], color=GOLD, stroke_width=5)
            new_t = T(steps[k], 28, WHITE).move_to([4.0, -2.0, 0])
            self.play(Create(seg), Transform(step_t, new_t) if k else FadeIn(new_t), run_time=0.7)
            if k == 0:
                step_t = new_t
            dot = Dot(pts[k + 1], radius=0.16, color=GREEN if k == 2 else GOLD)
            world.add(seg, dot)
            self.add(dot)
        ev = T("victim (x, y)", 24, GREEN).next_to(pts[3], RIGHT, buff=0.3)
        world.add(ev)
        self.play(FadeIn(ev), FadeOut(step_t), run_time=0.4)
        # stage b: rotate by psi
        head_b = T("b · rotate by ψ (GY-271 magnetometer)", 26, GOLD).move_to(head_a)
        north = Arrow([fw / 2 - 4.5, -1.6, 0], [fw / 2 - 4.5, 0.8, 0], color=BLUE, buff=0, stroke_width=4)
        east = Arrow([fw / 2 - 4.5, -1.6, 0], [fw / 2 - 2.1, -1.6, 0], color=BLUE, buff=0, stroke_width=4)
        ne = VGroup(north, east, T("N", 24, BLUE).next_to(north, UP, buff=0.1), T("E", 24, BLUE).next_to(east, RIGHT, buff=0.1))
        self.play(Transform(head_a, head_b), FadeIn(ne), run_time=0.4)
        self.play(Rotate(world, angle=0.5, about_point=o), run_time=1.2)
        psi = T("ψ = 29° from east", 26, BLUE).move_to([fw / 2 - 3.6, 1.9, 0])
        self.play(FadeIn(psi), run_time=0.3)
        # stage c: GPS
        head_c = T("c · offset from the PEB's GPS fix", 26, GOLD).move_to(head_a)
        grid = VGroup(*[Line([x, -fh / 2, 0], [x, fh / 2 - 1.1, 0], color=EDGE, stroke_width=1) for x in np.arange(-fw / 2, fw / 2, 1.0)],
                      *[Line([-fw / 2, y, 0], [fw / 2, y, 0], color=EDGE, stroke_width=1) for y in np.arange(-fh / 2, fh / 2 - 1.1, 1.0)])
        grid.set_z_index(-1)
        self.play(Transform(head_a, head_c), FadeIn(grid), run_time=0.5)
        peb_gps = T("PEB  35.8256° N, 10.6400° E", 22, WHITE).next_to(peb, DOWN, buff=0.25)
        ev_pt = world[-2].get_center()
        ev_gps = T("victim  35.8258° N, 10.6402° E", 26, GREEN, "BOLD").next_to(ev_pt, RIGHT, buff=0.4)
        self.play(FadeIn(peb_gps), Transform(ev, ev_gps), run_time=0.6)
        self.play(Indicate(world[-2], color=GREEN, scale_factor=2.0), run_time=0.6)
        self.wait(1.5)


CLIPS = {
    # name: (scene, pixel width, pixel height)   aspect = the slot in the deck
    "deposit": (Deposit, 1400, 802),        # slide 05, right column 5.5 x 3.15 in
    "mesh": (Mesh, 1980, 400),              # slide 09, mesh strip 12.13 x 2.45 in
    "translate": (Translate, 1956, 600),    # slide 11, lower area 12.13 x 3.72 in
}


def render(name):
    scene, w, h = CLIPS[name]
    out_dir = os.path.join(HERE, "media")
    with tempconfig({"pixel_width": w, "pixel_height": h, "frame_rate": 30, "background_color": BG,
                     "frame_height": 8.0 if name != "mesh" else 5.0,
                     "frame_width": 8.0 * w / h if name != "mesh" else 5.0 * w / h,
                     "media_dir": os.path.join(HERE, "_manim"), "output_file": "anim_" + name,
                     "disable_caching": True, "verbosity": "WARNING", "progress_bar": "none"}):
        sc = scene()
        sc.render()
        src = sc.renderer.file_writer.movie_file_path
    dst = os.path.join(out_dir, f"anim_{name}.mp4")
    os.replace(src, dst)
    print("wrote", dst)


if __name__ == "__main__":
    for n in (sys.argv[1:] or CLIPS):
        render(n)
