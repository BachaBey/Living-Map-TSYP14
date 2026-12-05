"""PEB (Paired Entry Beacons) exploded view for the user manual: two beacon cases linked by the UART cable.
PEB-Inside is a normal beacon; PEB-Outside uses the same case with two 18650 cells and a 4G LTE + GNSS modem.
Frame in mm: x along the pair (PEB-Inside 0..75, PEB-Outside OX..OX+75), y across (0..55), z up.
Run:  python peb3d.py <out dir>
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from zrender import render, rotation  # noqa: E402
from writer3d import annotate, box, cyl  # noqa: E402
from beacon3d import anchor, case  # noqa: E402

OX = 115          # x of PEB-Outside's case


def tube(pts, r=2.2, n=12):
    """Cable: a round tube along a polyline."""
    pts = np.asarray(pts, float)
    t = np.linspace(0, 2 * np.pi, n + 1)
    rings = []
    for i, p in enumerate(pts):
        d = pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]
        d /= np.linalg.norm(d)
        a = np.cross(d, [0, 1, 0]) if abs(d[1]) < 0.9 else np.cross(d, [1, 0, 0])
        a /= np.linalg.norm(a)
        b = np.cross(d, a)
        rings.append([p + r * (np.cos(u) * a + np.sin(u) * b) for u in t])
    tris = []
    for r0, r1 in zip(rings, rings[1:]):
        for k in range(n):
            tris += [[r0[k], r0[k + 1], r1[k + 1]], [r0[k], r1[k + 1], r1[k]]]
    return np.array(tris)


def esp32(x, z):
    return np.concatenate([box(x + 28, 26, z, x + 73, 52, z + 1.6),
                           box(x + 48, 31, z + 1.6, x + 66, 47, z + 4.6),     # radio module
                           box(x + 29, 35, z + 1.6, x + 35, 43, z + 4.6)])    # USB


def lid(x, z):
    return np.concatenate([box(x, 0, z, x + 75, 55, z + 2.5), box(x + 26, 41, z + 2.5, x + 34, 49, z + 3.5)])


def parts():
    P = []
    c = case()
    # ---- PEB-Inside: a normal beacon
    P.append(("in case", c, "Case"))
    z = 32
    P.append(("in cell", np.concatenate([cyl((5, 14, z + 9.5), 9.3, 65, axis="x"),
                                         box(3, 4, z, 6, 24, z + 19), box(70, 4, z, 73, 24, z + 19)]), "18650 cell"))
    z = 58
    P.append(("in perf", np.concatenate([box(8, 30, z, 26, 52, z + 1.6), box(11, 33, z + 1.6, 19, 37, z + 4.5),
                                         cyl((22, 44, z + 1.6), 1.2, 6, axis="z"), cyl((22, 49, z + 1.6), 1.2, 6, axis="z")]),
              "Switch"))
    z_esp = 78
    P.append(("in esp", esp32(0, z_esp), "ESP32"))
    P.append(("in bl", np.concatenate([cyl((12, 14, 100), 6, 9, axis="z"), cyl((30, 45, 100), 2.5, 7, axis="z")]),
              "Buzzer, LED"))
    P.append(("in lid", lid(0, 130), "Lid, number"))
    # ---- PEB-Outside: same case, two cells, 4G LTE + GNSS modem
    x = OX
    P.append(("out case", c + np.array([x, 0, 0]), "Case"))
    z = 32
    cells = np.concatenate([cyl((x + 5, 14, z + 9.5), 9.3, 65, axis="x"), cyl((x + 5, 36, z + 9.5), 9.3, 65, axis="x"),
                            box(x + 3, 4, z, x + 6, 47, z + 19), box(x + 70, 4, z, x + 73, 47, z + 19)])
    P.append(("out cells", cells, "2 × 18650"))
    P.append(("out esp", esp32(x, z_esp), "ESP32"))
    z = 100
    modem = np.concatenate([box(x + 4, 4, z, x + 64, 40, z + 1.6),
                            box(x + 12, 10, z + 1.6, x + 42, 32, z + 4.5),      # LTE module
                            box(x + 48, 10, z + 1.6, x + 60, 22, z + 3.5)])     # SIM holder
    P.append(("out modem", modem, "4G + GPS"))
    ant = np.concatenate([cyl((x + 62, 47, z + 1.6), 2.5, 34, axis="z"), box(x + 52, 44, z, x + 70, 52, z + 1.6)])
    P.append(("out ant", ant, "Antenna"))
    P.append(("out lid", lid(x, 150), "Lid"))
    # ---- UART cable between the two ESP32 boards (1–1.5 m in use, through the doorway)
    a = np.array([73, 39, z_esp + 3])
    b = np.array([x + 28, 39, z_esp + 3])
    s = np.linspace(0, 1, 40)
    pts = [a + (b - a) * u + np.array([0, 0, -30 * np.sin(np.pi * u)]) for u in s]
    pts = [a - [6, 0, 0]] + pts + [b + [6, 0, 0]]
    P.append(("cable", tube(pts), "UART cable"))
    return P


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else HERE
    yaw, elev = float(os.environ.get("YAW", -25)), float(os.environ.get("ELEV", 24))
    R = rotation(yaw, elev)
    P = parts()
    mesh = np.concatenate([p[1] for p in P])
    img, proj = render(mesh, None, px=900, yaw=yaw, elev=elev, return_proj=True)
    labels = []
    for key, m, t in P:
        if key == "cable":
            q = m.reshape(-1, 3)
            p = q[np.argsort(np.abs(q[:, 0] - (73 + OX + 28) / 2))[:30]].mean(0)   # middle of the cable
        else:
            p = anchor(m, R)
        labels.append((p, t))
    annotate(img, proj, labels, os.path.join(out, "peb_exploded.png"), pad=400, font=46)
    print("peb exploded done", img.shape)
