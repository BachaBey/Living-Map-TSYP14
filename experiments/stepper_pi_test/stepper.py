import argparse
from gpiozero import OutputDevice
from time import sleep

pins = [OutputDevice(p) for p in (17, 18, 27, 22)]

HALF = [(1,0,0,0), (1,1,0,0), (0,1,0,0), (0,1,1,0),
        (0,0,1,0), (0,0,1,1), (0,0,0,1), (1,0,0,1)]
FULL = [(1,1,0,0), (0,1,1,0), (0,0,1,1), (1,0,0,1)]  # two coils on: more torque

def rotate(turns, rpm=10, full_step=True, clockwise=True):
    seq = FULL if full_step else HALF
    steps_per_turn = 2048 if full_step else 4096
    if not clockwise:
        seq = seq[::-1]
    delay = 60 / (rpm * steps_per_turn)      # seconds between steps
    for i in range(int(turns * steps_per_turn)):
        for pin, val in zip(pins, seq[i % len(seq)]):
            pin.value = val
        sleep(delay)
    sleep(0.1)
    for pin in pins:
      pin.off()
if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("turns", type=float, help="number of rotations (can be 0.5, 2.25...)")
    p.add_argument("--rpm", type=float, default=10, help="speed, max about 15")
    p.add_argument("--half", action="store_true", help="half-step mode (smoother, slower)")
    p.add_argument("--ccw", action="store_true", help="counter-clockwise")
    a = p.parse_args()
    rotate(a.turns, a.rpm, not a.half, not a.ccw)