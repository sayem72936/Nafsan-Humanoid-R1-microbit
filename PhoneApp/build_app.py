#!/usr/bin/env python3
"""Builds NafsanHumanoid_Controller.html - the phone app of NAFSAN HUMANOID R1 (micro:bit edition).

Web Bluetooth app: open it in Chrome on Android (or Bluefy on iPhone), tap CONNECT, pick your
"BBC micro:bit". It sends the one-letter commands of MakeCode/robot.ts. Run:  python build_app.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "Common"))
import mb_app  # noqa: E402

H = lambda t, c, cls="": {"text": t, "hold": c, "cls": cls}          # walk while held  # noqa: E731
T = lambda t, c, cls="purple", st=None: {"text": t, "tap": c, "cls": cls, "status": st}  # noqa: E731

CFG = {
    "title": "NAFSAN HUMANOID R1", "sub": "2-legged walking robot · micro:bit edition", "accent": "#ff6d00",
    "tele": "Eyes -- cm",
    "items": [
        ("row", [H("▲", "F", "big acc")]),
        ("row", [H("⟲", "L", "big acc"), T("■", "S", "big red"), H("⟳", "R", "big acc")]),
        ("row", [H("▼", "B", "big acc")]),
        ("row", [H("◀ MOONWALK", "Y"), H("MOONWALK ▶", "T")]),
        ("slider", {"id": "spd", "label": "Speed", "min": 1, "max": 10, "value": 7, "cmd": "#", "digit": True,
                    "sendOnConnect": True}),
        ("sec", "Actions"),
        ("row", [T("WAVE", "W", st="Waving hello"), T("HANDS UP", "U", st="Hands up"), T("DANCE", "E", st="Dancing")]),
        ("row", [T("SWING", "Z", st="Swinging"), T("BOUNCE", "J", st="Bouncing"),
                 {"text": "HORN", "hold": "V", "up": "v", "cls": "grey"}]),
        ("sec", "Modes"),
        ("row", [T("MANUAL", "M", "grey", "Manual"), T("AUTO AVOID", "A", "grey", "Auto obstacle avoid"),
                 T("HOME", "P", "grey", "Home pose")]),
        ("row", [T("CALIBRATE", "C", "grey", "Calibrate: all servos at 90°"),
                 T("SERVO TEST", "X", "grey", "Servo test: each joint in turn")]),
    ],
    "note": "Held arrows walk, release = stop. Android: Chrome · iPhone: Bluefy browser.<br>"
            "micro:bit buttons: A = calibrate · B = wave · A+B = auto avoid",
}

if __name__ == "__main__":
    out = os.path.join(HERE, "NafsanHumanoid_Controller.html")
    mb_app.build(CFG, out)
    mb_app.screenshot(out, os.path.join(HERE, "..", "Images", "phone_app.png"), 1180)
