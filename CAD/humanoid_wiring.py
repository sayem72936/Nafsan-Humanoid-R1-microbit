#!/usr/bin/env python3
"""Draws Images/humanoid_wiring_diagram.svg and .png - NAFSAN HUMANOID R1, micro:bit edition.

Run:  python humanoid_wiring.py      (the PNG needs Chrome or Edge, the SVG does not)
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mb_wiring  # noqa: E402

ROOT = os.path.dirname(HERE)
CFG = {
    "title": "NAFSAN HUMANOID R1",
    "servos": [("S1", ("LEFT", "hip")), ("S2", ("RIGHT", "hip")),
               ("S3", ("LEFT", "ankle")), ("S4", ("RIGHT", "ankle")),
               ("S5", ("LEFT", "arm")), ("S6", ("RIGHT", "arm"))],
    "sonar": "HC-SR04P (eyes, in the face)",
    "buck_amps": "3 A",
    "map_title": "WHICH SERVO IS WHICH",
    "map_lines": ["LEFT / RIGHT = the robot's own left / right:",
                  "  hips  S1 left · S2 right   (under the body, turn the legs)",
                  "  ankles S3 left · S4 right  (in the legs, tilt the feet)",
                  "  arms  S5 left · S6 right   (in the side walls)",
                  "HC-SR04P: VCC → 3V3, TRIG → P1, ECHO → P2, GND → G",
                  "micro:bit display faces forward: the forehead window.",
                  "S7 / S8 stay free."],
}

if __name__ == "__main__":
    mb_wiring.draw(CFG, os.path.join(ROOT, "Images", "humanoid_wiring_diagram.svg"),
                   os.path.join(ROOT, "Images", "humanoid_wiring_diagram.png"))
