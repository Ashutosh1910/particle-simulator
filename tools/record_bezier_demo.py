#!/usr/bin/env python3
"""Records a short demo of the Bezier curve scene and the Curve tool.

    python3 tools/record_bezier_demo.py --psim ./psim --out bezier.mp4

Same setup as record_demo.py (Xvfb + xdotool + the app's --record option).
Coordinates match the default 1600x900 layout.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from demo_driver import Driver  # noqa: E402

BEZIER_SCENE = 12
BTN_RUN = (1277, 100)
NEW_CURVE, DEGREE_UP = (1292, 335), (1410, 335)   # Curve tool section
TAB_VIEW = (1527, 423)
T_SLIDER_Y, T_SLIDER_X0, T_SLIDER_X1 = 657, 1364, 1534  # View tab: t slider

# scene control points in the 1600x900 window (world 2..1218 x 48..870)
VALLEY_P3 = (756, 862)
RAMP_P3 = (707, 360)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--psim", default="./psim")
    ap.add_argument("--out", default="bezier.mp4")
    ap.add_argument("--work-dir", default="/tmp/psim-bezier-demo")
    args = ap.parse_args()

    d = Driver(os.path.abspath(args.psim), os.path.abspath(args.out), scene=BEZIER_SCENE, work_dir=args.work_dir)
    d.pos = (800, 450)

    def right_click(x, y):
        # held across frames: raylib samples the buttons once per frame
        d.glide(x, y, 16)
        d._xdo("mousedown", 3)
        d.wait(3)
        d._xdo("mouseup", 3)
        d.wait(3)

    d.caption("Bezier curves of any degree, and they are solid:\nballs pour down a cubic ramp into a degree-5 valley")
    d.seconds(4)
    d.caption("de Casteljau: interpolate the control polygon at t, again and again,\nuntil one point is left: that point is B(t)")
    d.seconds(4.5)

    d.caption("Grab a round handle while it runs: the curve sweeps\nto its new shape and pushes what it touches")
    d.drag([VALLEY_P3, (756, 520)], frames_per_leg=80, hold_end=40)
    d.drag([(756, 520), (756, 700)], frames_per_leg=40)
    d.seconds(1)
    d.drag([RAMP_P3, (930, 430)], frames_per_leg=50, hold_end=10)
    d.seconds(2)

    d.caption("Curve tool (B): New curve, then click to place control points")
    d.key("b", 10)
    d.click(*NEW_CURVE, glide_frames=24)
    for p in [(600, 210), (700, 330), (820, 200), (890, 300)]:
        d.click(*p, glide_frames=16)
        d.wait(10)
    d.seconds(1)

    d.caption("Click a dashed edge to insert a point, drag points around,\nright-click a point to delete it")
    d.drag([(760, 265), (760, 400)], frames_per_leg=30, hold_end=10)
    d.seconds(0.6)
    right_click(890, 300)
    d.seconds(1)

    d.caption("Degree +1: the exact same curve with one more control point")
    d.click(*DEGREE_UP, glide_frames=24)
    d.seconds(2.5)

    d.caption("Drop a few balls on it (Ball tool) and run")
    d.key("4", 8)
    for x in range(630, 880, 40):
        d.click(x, 140, glide_frames=8)
    d.click(*BTN_RUN, glide_frames=20)
    d.seconds(4)

    d.caption("View tab: scrub t by hand; the card shows each point's\nBernstein weight, the curvature and the length")
    d.click(*TAB_VIEW, glide_frames=20)
    d.drag([(T_SLIDER_X0 + 20, T_SLIDER_Y), (T_SLIDER_X1 - 4, T_SLIDER_Y), (T_SLIDER_X0 + 50, T_SLIDER_Y)], frames_per_leg=90)
    d.seconds(2)
    d.caption("")
    d.seconds(0.5)
    d.finish()


if __name__ == "__main__":
    main()
