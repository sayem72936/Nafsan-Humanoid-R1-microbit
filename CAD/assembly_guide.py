#!/usr/bin/env python3
"""NAFSAN HUMANOID R1 - step-by-step assembly pictures with labels (callouts) for the build guide.

Run: python assembly_guide.py   ->  ../Images/guide/*.png   (takes a few minutes)
     ONLY=guide_03 python assembly_guide.py   renders just the pictures whose name contains guide_03
"""
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import humanoid_generator as g         # noqa: E402

OUT = os.path.join(g.IMG_DIR, "guide")
BG = (244, 246, 250)
INK = (38, 50, 56)
ACCENT = (230, 81, 0)
FONT_B = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_R = r"C:\Windows\Fonts\segoeui.ttf"
SS = 2                      # supersampling


def font(path, size):
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


F_TITLE, F_LAB, F_SUB = font(FONT_B, 30), font(FONT_B, 19), font(FONT_R, 16)


def shot(items, name, title, labels, az=-35, el=28, W=1100, H=820, margin=345):
    """Render items, then add a title and labels in the side margins with leader lines.
    labels: list of (text, xyz) or (text, xyz, 'L'/'R'). Text: 'Bold line|smaller line|...'."""
    only = os.environ.get("ONLY")
    if only and not any(k in name for k in only.split(",")):
        return
    tmp = os.path.join(OUT, "_tmp.png")
    g.render(items, tmp, az=az, el=el, W=W * SS, Hh=H * SS, bg=BG)
    img = Image.open(tmp).convert("RGB").resize((W, H), Image.LANCZOS)
    os.remove(tmp)
    top = 70
    canvas = Image.new("RGB", (W + 2 * margin, H + top + 20), BG)
    canvas.paste(img, (margin, top))
    d = ImageDraw.Draw(canvas)
    d.rectangle([0, 0, canvas.width, 8], fill=ACCENT)
    d.text((28, 22), title, font=F_TITLE, fill=INK)

    anchors = []
    for lab in labels:
        text, p = lab[0], lab[1]
        ax, ay = g.project([p])[0] / SS
        ax, ay = ax + margin, ay + top
        side = lab[2] if len(lab) > 2 else ("L" if ax < margin + W / 2 else "R")
        lines = text.split("|")
        hgt = 24 + 20 * (len(lines) - 1)
        anchors.append(dict(ax=ax, ay=ay, side=side, lines=lines, h=hgt))
    for side in "LR":
        grp = sorted([a for a in anchors if a["side"] == side], key=lambda a: a["ay"])
        y = top + 10
        for a in grp:                                   # push down so labels don't overlap
            a["ly"] = max(a["ay"] - a["h"] / 2, y)
            y = a["ly"] + a["h"] + 12
        ymax = canvas.height - 10
        for a in reversed(grp):                         # pull back up if we ran off the bottom
            if a["ly"] + a["h"] > ymax:
                a["ly"] = ymax - a["h"]
            ymax = a["ly"] - 12
    for a in anchors:
        left = a["side"] == "L"
        tx = margin - 22 if left else margin + W + 22
        ly_mid = a["ly"] + 12
        ex = margin - 12 if left else margin + W + 12
        d.line([(a["ax"], a["ay"]), (ex, ly_mid)], fill=ACCENT, width=2)
        d.line([(ex, ly_mid), (tx + (6 if left else -6), ly_mid)], fill=ACCENT, width=2)
        d.ellipse([a["ax"] - 5, a["ay"] - 5, a["ax"] + 5, a["ay"] + 5], fill=ACCENT, outline=(255, 255, 255), width=2)
        y = a["ly"]
        for i, ln in enumerate(a["lines"]):
            f = F_LAB if i == 0 else F_SUB
            w = d.textlength(ln, font=f)
            d.text((tx - w if left else tx, y), ln, font=f, fill=INK if i == 0 else (84, 110, 122))
            y += 24 if i == 0 else 20
    path = os.path.join(OUT, name)
    canvas.save(path, optimize=True)
    print("  picture", name)


# ------------------------------------------------------------------ building blocks
HW = dict(g.hw_static())
HORN_W = (240, 240, 240)
TOP = g.TUB_H + g.LID_T
SY = g.SY


def mv(m, d):
    return m.translate(tuple(float(v) for v in d))


def shift(items, d):
    return [(mv(m, d), c) for m, c in items]


def add(p, d):
    return tuple(np.asarray(p, float) + np.asarray(d, float))


def hw(*names):
    out = []
    for n in names:
        if n == "board":
            out += g.board_detail()
            continue
        out.append((HW[n], g.hw_colour(n)))
        if n == "sr04":
            for sy in (1, -1):
                out.append((g.cyl_x(sy * g.SR04_EYE_DY, g.Z_EYE, g.SR04_X + 0.05, g.SR04_X + g.SR04_EYE_L + 0.05,
                                    g.SR04_EYE_R + 0.05), g.EYE_SILVER))
                out.append((g.cyl_x(sy * g.SR04_EYE_DY, g.Z_EYE, g.SR04_X + g.SR04_EYE_L - 0.6,
                                    g.SR04_X + g.SR04_EYE_L + 0.15, g.SR04_EYE_R - 1.2), (60, 62, 66)))
    return out


def body():
    return [(g.body(), g.ORANGE)]


def lid():
    return [(g.lid(), g.DARK)] + hw("switch")


def servos(*names):
    return [(HW[n], g.BLUE) for n in names]


HIPS = ("hipservo_L", "hipservo_R")
ARMS = ("armservo_L", "armservo_R")
INSIDE = ("battery", "buck")


def leg_items(side, parts=("hiphorn", "leg", "ankleservo", "anklehorn", "foot"), offset=None, yaw=0.0, roll=0.0):
    offset = offset or {}
    la = g.leg_assembly(side, yaw, roll)
    col = {"leg": g.DARK, "foot": g.ORANGE, "ankleservo": g.BLUE}
    return [(mv(la[n], offset.get(n, (0, 0, 0))), col.get(n, HORN_W)) for n in parts]


def arm_items(side, a=90.0, parts=("armhorn", "arm"), offset=None):
    offset = offset or {}
    aa = g.arm_assembly(side, a)
    return [(mv(aa[n], offset.get(n, (0, 0, 0))), HORN_W if n == "armhorn" else g.ORANGE) for n in parts]


def hip_shaft(side):
    return (g.HIP_X, SY[side] * g.HIP_Y, g.Z_HORN)


def leg_pt(side, p, yaw=0.0):
    return tuple(g.pt(g.T_leg(side, yaw), p))


def foot_pt(side, p):
    return tuple(g.pt(g.foot_frame(side), p))


def arm_pt(side, p, a=90.0):
    return tuple(g.pt(g.T_arm(side, a), p))


def main():
    os.makedirs(OUT, exist_ok=True)
    print("Building parts ...")
    g.body(), g.lid(), g.tray(), g.leg_part(), g.foot_part("L"), g.foot_part("R"), g.arm_part()

    # ------------------------------------------------------------------ 0. parts map (exploded)
    LIFT_LID, LIFT_TRAY, BACK = 120.0, 75.0, -95.0
    it = body() + servos(*HIPS, *ARMS)
    it += shift(lid(), (0, 0, LIFT_LID)) + shift(hw("lid_screws"), (0, 0, LIFT_LID + 12))
    it += shift(hw("tray", "board"), (0, 0, LIFT_TRAY))
    it += shift(hw("sr04"), (45, 0, 0))
    it += shift(hw(*INSIDE), (BACK, 0, 0))
    for side in g.SIDES:
        s = SY[side]
        it += leg_items(side, ("hiphorn",), offset={"hiphorn": (0, 0, -12)})
        it += leg_items(side, ("leg",), offset={"leg": (0, 0, -30)})
        it += leg_items(side, ("ankleservo", "anklehorn"), offset={"ankleservo": (-40, 0, -30), "anklehorn": (-40, 0, -30)})
        it += leg_items(side, ("foot",), offset={"foot": (35, 0, -55)})
        it += arm_items(side, 0.0, offset={"armhorn": (0, s * 22, 0), "arm": (0, s * 45, 0)})
    shot(it, "guide_00_parts_map.png", "Which part goes where", [
        ("Lid|printed, dark - switch clips in", (-20, -30, TOP + LIFT_LID)),
        ("4 x M3 x 10|lid screws", (g.POSTS[3][0], g.POSTS[3][1], TOP + LIFT_LID + 14)),
        ("Tray + micro:Driver + micro:bit|on the ledges inside the body", (g.BOARD_CX, -20, g.Z_BRD + LIFT_TRAY + 12)),
        ("HC-SR04 'eyes'|behind the face", (g.SR04_X + 45 + 8, -g.SR04_EYE_DY, g.Z_EYE)),
        ("Body|printed, orange", (g.BX1, 30, 20)),
        ("Battery + buck converter|go INSIDE the body", (BACK - 20, -30, 25)),
        ("Arm servo x2 (SG90)|in the side walls", (g.ARM_X, -g.BY, g.Z_SH)),
        ("Arm x2|printed, orange", arm_pt("R", (0, g.ARM_T, -30), 0.0) + np.array([0, -45, 0])),
        ("Hip servo x2 (SG90)|under the floor, shaft down", (g.HIP_X + 8, -g.HIP_Y, -4)),
        ("Leg x2|printed, dark", leg_pt("R", (8, -g.LEG_W, -40))),
        ("Ankle servo x2 (SG90)|slides into the leg", add(leg_pt("R", (g.X_S0 + 8, -8, g.Z_ANK)), (-40, 0, -30))),
        ("Foot LEFT + foot RIGHT|printed, orange", add(foot_pt("R", (0, -10, -g.SOLE_D)), (35, 0, -55))),
        ("Single-arm horns x6|come with the servos", add(hip_shaft("L"), (0, 0, -12))),
    ], az=-60, el=22, W=1200, H=1000)

    # ------------------------------------------------------------------ 1. hip servos (from below)
    drop = 45.0
    it = body() + servos("hipservo_L") + shift(servos("hipservo_R"), (0, 0, -drop))
    ear = g.pt(g.T_hip_servo("R"), (g.FL_HOLES[1], 0, g.FL_Z + g.FL_T))
    shot(it, "guide_01_hip_servos.png", "Step 1 - Hip servos into the floor (from below)", [
        ("Case up into the window|shaft DOWN, towards the middle", add(hip_shaft("R"), (0, 0, -drop))),
        ("Ears flat under the floor|2 ear screws each, from below", add(ear, (0, 0, -drop))),
        ("Case towards the FRONT", (g.HIP_X + 14, g.HIP_Y, -3)),
        ("Cable hole|feed the cable up into the body", (g.HIP_X, -(g.HIP_Y - 11), 0.0)),
        ("Strap slots|for the battery (step 2)", ((g.BATT_X[0] + g.BATT_X[1]) / 2, g.IY - 1.9, 0.0)),
    ], az=-50, el=-38)

    # ------------------------------------------------------------------ 2. battery, buck
    it = body() + servos(*HIPS) + hw(*INSIDE)
    bx = (g.BATT_X[0] + g.BATT_X[1]) / 2
    shot(it, "guide_02_battery_buck.png", "Step 2 - Battery and buck converter (inside, on the floor)", [
        ("2 x 18650 holder|on its side, against the BACK wall", (bx, 10, g.FLOOR_T + g.BATT[1])),
        ("Velcro strap|through the 2 floor slots", (bx, -(g.IY - 1.9), g.FLOOR_T)),
        ("Buck converter|foam tape, in the middle|set it to 5.0 V first!", (3, 0, g.FLOOR_T + 6)),
        ("Hip servo tops|between them: keep cables tidy", (g.HIP_X - 10, g.HIP_Y, 16)),
    ], az=-150, el=58)

    # ------------------------------------------------------------------ 3. arm servos
    out = 40.0
    it = body() + servos(*HIPS, "armservo_L") + hw(*INSIDE) + shift(servos("armservo_R"), (0, -out, 0))
    ear = g.pt(g.T_arm_servo("R"), (g.FL_HOLES[0], 0, g.FL_Z + g.FL_T))
    shot(it, "guide_03_arm_servos.png", "Step 3 - Arm servos into the side walls (from outside)", [
        ("Case in through the window|shaft OUTWARD, at the back", add(g.pt(g.T_arm_servo("R"), (0, 0, g.SV_H + 3)), (0, -out, 0))),
        ("Ears flat on the outside|2 ear screws each, into the wall rib", add(ear, (0, -out, 0))),
        ("Cable inside|to the micro:Driver later", (g.ARM_X + 12, -g.IY + 2, g.Z_SH - 7)),
        ("Same on the left side", (g.ARM_X, g.BY, g.Z_SH + 8)),
    ], az=-70, el=22)

    # ------------------------------------------------------------------ 4. HC-SR04
    back, up = g.SR04_EYE_L + 2.0, 30.0
    it = body() + servos(*HIPS, *ARMS) + hw(*INSIDE) + shift(hw("sr04"), (-back, 0, up))
    shot(it, "guide_04_sr04.png", "Step 4 - HC-SR04 eyes behind the face", [
        ("HC-SR04|lower it in behind the face, pins DOWN", (g.SR04_X - back - 2, 15, g.Z_SR + g.SR04_PCB[1] + up)),
        ("then push it FORWARD|the eyes go through the 2 holes", (g.BX1, -g.SR04_EYE_DY, g.Z_EYE + g.SR04_EYE_R)),
        ("Plug a 4-wire cable on first|VCC TRIG ECHO GND", (g.SR04_X - back - 3, 0, g.Z_SR - 15 + up)),
        ("The tray (step 5) locks it in", (g.SR04_BACK - 4, -30, g.Z_TRAY)),
    ], az=-150, el=40)

    # ------------------------------------------------------------------ 5. tray + board
    up = 45.0
    it = body() + servos(*HIPS, *ARMS) + hw(*INSIDE, "sr04") + shift(hw("tray", "board"), (0, 0, up))
    x0 = g.BOARD_CX - g.mb_hw.BOARD_D / 2
    mbx = g.BOARD_CX - g.mb_hw.SOCKET_Y
    shot(it, "guide_05_tray_board.png", "Step 5 - Tray, micro:Driver and micro:bit", [
        ("micro:Driver|foam tape pads on the tray,|micro:bit socket at the FRONT", (g.BOARD_CX - 15, -20, g.Z_BRD + 12 + up)),
        ("micro:bit V2|display FORWARD (to the face)", (mbx, 0, g.Z_BRD + g.mb_hw.MB_TOP + up)),
        ("Tray|drops onto the 2 side ledges", (g.IX0 + 6, 20, g.Z_TRAY + g.TRAY_T + up)),
        ("Front edge of the tray|stops the HC-SR04 moving back", (g.TRAY_X1, 30, g.Z_TRAY + up)),
        ("Cables up through the|slots in the tray", (-10, 35, g.Z_TRAY + up)),
        ("Ledges", (0, -g.IY + 1, g.Z_TRAY)),
        ("Forehead window|display + buttons A / B", (g.BX1, -20, g.WIN_Z[1] - 4)),
    ], az=-50, el=35)

    # ------------------------------------------------------------------ 6. wiring + upload + centre
    it = body() + servos(*HIPS, *ARMS) + hw(*INSIDE, "sr04", "tray", "board")
    for side in g.SIDES:
        it += leg_items(side, ("ankleservo",), offset={"ankleservo": (-30, 0, -10)})
    shot(it, "guide_06_wiring.png", "Step 6 - Wire, upload, centre the servos", [
        ("Servo plugs S1..S6|hips, ankles, arms (L before R)", (x0 + 12, -10, g.Z_BRD + 24)),
        ("Plug order G-VIN-S|brown on G, orange on S", (x0 + 12, 20, g.Z_BRD + 24)),
        ("Flash the .hex (USB, micro:bit top)|then press A on the micro:bit:|every servo goes to 90 deg", (mbx, 0, g.Z_BRD + g.mb_hw.MB_TOP)),
        ("Ankle servos: plug in now|fitted into the legs in step 7", leg_pt("R", (g.X_S0 - 22, 0, g.Z_ANK - 10))),
        ("Leave it switched on|for steps 7 - 9", (g.IX0, 0, g.TUB_H)),
    ], az=-90, el=62)

    # ------------------------------------------------------------------ 7. legs + ankle servos
    drop, back = 28.0, 34.0
    base = body() + servos(*HIPS, *ARMS) + hw(*INSIDE, "sr04", "tray", "board")
    it = base + leg_items("L", ("hiphorn", "leg", "ankleservo", "anklehorn"))
    it += leg_items("R", ("hiphorn", "leg"), offset={"hiphorn": (0, 0, -drop), "leg": (0, 0, -drop)})
    it += leg_items("R", ("ankleservo",), offset={"ankleservo": (-back, 0, -drop)})
    shot(it, "guide_07_legs.png", "Step 7 - Legs and ankle servos (power ON, calibrate pose)", [
        ("Horn into the leg's top pocket|then push onto the hip shaft", add(hip_shaft("R"), (0, 0, -drop))),
        ("Leg points straight FORWARD|(front wall at the front)", leg_pt("R", (g.XF + g.FW_T, -10, -10), 0) + np.array([0, 0, -drop])),
        ("Horn screw|from below, BEFORE the ankle servo", leg_pt("R", (0, 0, g.PLATE_BOT - 1)) + np.array([0, 0, -drop])),
        ("Ankle servo|slides in from behind, shaft forward|and to the OUTSIDE", add(leg_pt("R", (g.X_S0, -10, g.Z_ANK)), (-back, 0, -drop))),
        ("2 ear screws|from behind into the front wall", leg_pt("L", (g.XF - 1, g.FL_HOLE / 2, g.Z_ANK))),
    ], az=-40, el=8)

    # ------------------------------------------------------------------ 8. feet
    fwd = 30.0
    it = base + leg_items("L") + leg_items("R", ("hiphorn", "leg", "ankleservo"))
    it += leg_items("R", ("anklehorn", "foot"), offset={"anklehorn": (fwd, 0, 0), "foot": (fwd, 0, 0)})
    shot(it, "guide_08_feet.png", "Step 8 - Feet (power still ON)", [
        ("Horn into the foot's pocket|horn arm pointing DOWN", add(foot_pt("R", (-g.POCKET, 0, -6)), (fwd, 0, 0))),
        ("Push onto the ankle shaft|sole flat, toes forward", foot_pt("R", (-g.POCKET - 2, 0, 0))),
        ("Horn screw|from the front", add(foot_pt("R", (3, 0, 0)), (fwd, 0, 0))),
        ("LEFT and RIGHT feet differ|the wide side goes OUTSIDE", foot_pt("L", (0, 14, -g.SOLE_D))),
    ], az=-35, el=12)

    # ------------------------------------------------------------------ 9. arms
    out = 30.0
    it = base + leg_items("L") + leg_items("R") + arm_items("L", 90.0)
    it += arm_items("R", 90.0, offset={"armhorn": (0, -out, 0), "arm": (0, -out, 0)})
    shot(it, "guide_09_arms.png", "Step 9 - Arms (power still ON)", [
        ("Horn into the arm's pocket|then push onto the arm shaft", add(arm_pt("R", (0, 0, 0)), (0, -out - 2, 0))),
        ("Arm points straight FORWARD|in the calibrate pose (90 deg)", add(arm_pt("R", (0, g.ARM_T, -g.ARM_L)), (0, -out, 0))),
        ("Horn screw|from the outside", add(arm_pt("R", (0, g.ARM_T, 0)), (0, -out, 0))),
        ("Same on the left", arm_pt("L", (0, g.ARM_T, -g.ARM_L))),
    ], az=-60, el=18)

    # ------------------------------------------------------------------ 10. lid
    up = 45.0
    it = base + leg_items("L") + leg_items("R") + arm_items("L", 10) + arm_items("R", 10)
    it += shift(lid(), (0, 0, up)) + shift(hw("lid_screws"), (0, 0, up + 14))
    sx, sy = g.POSTS[2]
    shot(it, "guide_10_lid.png", "Step 10 - Lid on", [
        ("Switch|press into the lid, wired first", (g.SWITCH[0], g.SWITCH[1], TOP + up + 2)),
        ("Slot|the micro:bit top edge pokes through", (mbx, -15, TOP + up)),
        ("3 pins under the lid|press the tray down", (g.PINS[1][0], g.PINS[1][1], g.Z_TRAY + g.TRAY_T + up)),
        ("4 x M3 x 10|into the corner posts", (sx, sy, TOP + up + 16)),
        ("NAFSAN text reads from the front", (0, 0, TOP + up)),
    ], az=-35, el=30)

    # ------------------------------------------------------------------ 11. finished
    it = g.assembly_items({"armR": 150.0, "armL": 10.0})
    shot(it, "guide_11_finished.png", "Finished - now trim the servos (section 8)", [
        ("HC-SR04 eyes|auto-avoid mode", (g.BX1 + 10, g.SR04_EYE_DY, g.Z_EYE)),
        ("Power switch", (g.SWITCH[0], g.SWITCH[1], TOP + 2)),
        ("micro:bit|face screen, USB on top", (g.BX1, -12, g.WIN_Z[1] - 6)),
        ("Arm servo|swings the arm", (g.ARM_X, -g.BY - 3, g.Z_SH)),
        ("Hip servo|turns the leg", (g.HIP_X, -g.HIP_Y, -6)),
        ("Ankle servo|tilts the foot", leg_pt("R", (g.XF + g.FW_T, -8, g.Z_ANK))),
        ("Foot", foot_pt("L", (10, 10, -g.SOLE_D))),
    ], az=-25, el=14)


if __name__ == "__main__":
    main()
