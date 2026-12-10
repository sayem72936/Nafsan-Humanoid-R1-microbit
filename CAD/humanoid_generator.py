#!/usr/bin/env python3
"""
NAFSAN HUMANOID R1 - parametric 3D model generator
==================================================
Otto-style 2-legged walking humanoid - micro:bit edition: BBC micro:bit V2 on a DFRobot
micro:Driver (DFR0548), 6 x SG90 micro servos (left/right hip, left/right ankle, left/right arm),
Bluetooth LE built into the micro:bit, HC-SR04P (3.3 V) ultrasonic "eyes",
2 x 18650 cells + 5 V / 3 A buck converter feeding the micro:Driver.
The micro:bit display is the robot's "forehead screen": it shows through a window above the eyes.

Run:   python humanoid_generator.py      (writes CAD/build/*.stl and Images/*.png)
Then:  python check_fit.py                (fit / collision / balance tests - must say ALL CHECKS PASSED)
       python bed_layouts.py              (200 x 200 mm combined print beds -> STL/)
Needs: pip install manifold3d numpy

All dimensions in millimetres.  Coordinate system of the assembled robot:
  x = forward, y = left, z = up, z = 0 is the UNDERSIDE of the body floor.

Printed parts (9):
  body       - the big "head-body" box: floor, 4 walls, face with the HC-SR04 eyes, a smile and a
               window above the eyes for the micro:bit display and buttons.
               Hip servos hang below the floor, arm servos sit in the side walls.
  lid        - the roof: power switch, engraved NAFSAN / HUMANOID R1, a slot for the micro:bit's top
               edge (USB from above) and 3 pins that hold the tray down
  tray       - shelf for the micro:Driver board; also locks the HC-SR04
  leg x2     - on the hip servo horn (turns the leg = hip "yaw"); holds the ankle servo. Identical.
  foot L, R  - on the ankle servo horn (rolls the foot = ankle "roll"). Mirror images.
  arm x2     - on the arm servo horns (swing forward / up). Identical.
"""
import math
import os
import struct
import zlib
from functools import lru_cache

import numpy as np
from manifold3d import CrossSection, FillRule, JoinType, Manifold, OpType

import mb_hw
import text3d

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
STL_DIR = os.path.join(HERE, "build")
IMG_DIR = os.path.join(ROOT, "Images")

# ============================ PARAMETERS ===================================
SEG = 64

# ---- SG90 micro servo (measure yours; values are typical TowerPro-style SG90) ----
SV_L = 22.8            # case length
SV_W = 12.2            # case width
SV_H = 22.7            # case height (bottom -> top of case, without the gear dome)
SV_SHAFT_END = 5.9     # shaft centre -> nearest end of the case
FL_L = 32.4            # flange (mounting ears) overall length
FL_T = 2.5             # flange thickness
FL_Z = 15.9            # case bottom -> underside of the flange
FL_HOLE = 27.8         # flange screw hole spacing
DOME_R, DOME_TOP = 5.9, 26.0       # round gear dome on top of the case
SPLINE_R = 2.4
HORN_TOP = 32.4        # case bottom -> top face of the fitted horn
HORN_T = 1.6           # single-arm horn: arm thickness
HORN_HUB_R, HORN_HUB_H = 3.6, 4.0
HORN_ARM = 15.0        # hub centre -> centre of the rounded arm tip
HORN_ROOT_W, HORN_TIP_W = 5.8, 4.0
HORN_FIT = 0.2         # clearance around the horn in the pockets
SV_FIT = 0.3           # clearance around a servo case
PILOT = 1.7            # pilot hole for the M2 self-tapping screws that come with the servo
POCKET = HORN_T + 0.2  # depth of every horn pocket

# ---- body ----
BX0, BX1, BY, BR = -41.5, 33.0, 45.0, 10.0      # outside of the body box (x back..front, y half width)
TUB_H, FLOOR_T, WALL, LID_T = 90.0, 3.5, 2.2, 3.0   # micro:bit edition: 6 mm longer, 12 mm taller
IX0, IX1, IY = BX0 + WALL, BX1 - WALL, BY - WALL  # inside faces of the walls
M3, M3_TAP = 3.4, 2.6
ENGRAVE = 0.8

# ---- hips and legs (x forward, y left, z up in the leg frame; origin = hip axis at the horn's top face) ----
HIP_X, HIP_Y = 0.0, 26.0
Z_HORN = FL_Z - HORN_TOP           # hip horn top face in the robot (-16.5): the hip servo hangs below the floor
PLATE_BOT = -3.5                   # leg top plate: from +POCKET (touching the horn side) down to here
X_S0 = -10.0                       # ankle servo: case end (away from the shaft), leg frame x
XF = X_S0 + FL_Z + FL_T            # front wall inner face (the ankle servo ears press on it)
FW_T = 3.0                         # front wall thickness
X_H = X_S0 + HORN_TOP              # ankle horn top face
CASE_X0, CASE_X1 = -(SV_L - SV_SHAFT_END), SV_SHAFT_END
CASE_CX = (CASE_X0 + CASE_X1) / 2  # -5.5: case centre seen from the shaft
SHAFT_OFF = -CASE_CX               # ankle shaft sits 5.5 mm outward of the leg centre
Z_ANK = PLATE_BOT - 0.5 - SV_W / 2  # ankle axis height in the leg frame
LEG_W = FL_L / 2 + 0.4 + 2.4       # half width of the leg
SOLE_D, SOLE_T = 17.5, 3.0         # ankle axis -> top of the sole, sole thickness
SOLE_X = (-24.0, X_H + 3.0)        # sole, leg frame x
SOLE_Y = (-14.0, 22.0)             # sole, leg frame y for the LEFT foot (outer side = +y)
Z_ANK_W = Z_HORN + Z_ANK           # ankle axis in the robot at the neutral pose
Z_GROUND = Z_ANK_W - SOLE_D - SOLE_T

# ---- arms ----
ARM_X, Z_SH = -2.0, 37.5           # shoulder (arm servo shaft) position
ARM_Y = BY + HORN_TOP - FL_Z       # arm horn top face, |y|
ARM_L, ARM_T = 44.0, 3.2           # shoulder -> hand centre, thickness outside the pocket

# ---- electronics (for the fit tests and the layout) ----
BATT = (77.0, 41.0, 21.0)          # 2 x 18650 holder (length, width, height) - stands on its side at the back
BATT_X = (IX0 + 1.0, IX0 + 1.0 + BATT[2])
Z_TRAY, TRAY_T, FOAM = 48.0, 2.5, 1.0
Z_BRD = Z_TRAY + TRAY_T + FOAM     # underside of the expansion board
SR04_PCB = (45.0, 20.0, 1.6)       # HC-SR04 board
SR04_EYE_R, SR04_EYE_DY, SR04_EYE_L = 8.0, 13.0, 12.0
SR04_X = IX1                       # front face of the HC-SR04 board (pressed against the inside of the face)
Z_SR = 40.5                        # bottom edge of the HC-SR04 board
Z_EYE = Z_SR + SR04_PCB[1] / 2
SR04_BACK = SR04_X - SR04_PCB[2] - 3.0     # back of the chips on the HC-SR04
MB_ROT = 90.0                      # micro:Driver turned so the micro:bit display faces FORWARD
BOARD_CX = SR04_BACK - 0.5 - mb_hw.BOARD_D / 2  # the board sits as far forward as the HC-SR04 allows
BOARD_CY = 0.0
WIN_Z = (Z_SR + 22.5, TUB_H - 2.5)  # forehead window (display + A / B buttons), above the eyes
TRAY_X1 = SR04_BACK - 0.4                   # the tray's front edge locks the HC-SR04 in place
SWITCH = (-12.0, 35.6, 19.2, 13.2)  # KCD1 mini rocker cut-out in the lid (x, y, size x, size y)
POSTS = [(IX0 + 4.6, IY - 4.2), (IX0 + 4.6, -(IY - 4.2)), (IX1 - 4.6, IY - 4.2), (IX1 - 4.6, -(IY - 4.2))]
PINS = [(16.0, IY - 4.2), (16.0, -(IY - 4.2)), (-14.0, -(IY - 4.2))]   # lid pins that press the tray down

BRAND, MODEL = "NAFSAN", "HUMANOID R1"
SIDES = ("L", "R")
SY = {"L": 1.0, "R": -1.0}

# ============================ HELPERS ======================================


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cyl_z(x, y, z0, z1, r, seg=SEG):
    return Manifold.cylinder(z1 - z0, r, r, seg).translate((x, y, z0))


def cyl_x(y, z, x0, x1, r, seg=SEG):
    return Manifold.cylinder(x1 - x0, r, r, seg).rotate((0, 90, 0)).translate((x0, y, z))


def cyl_y(x, z, y0, y1, r, seg=SEG):
    return Manifold.cylinder(y1 - y0, r, r, seg).rotate((-90, 0, 0)).translate((x, y0, z))


def circle(x, y, r, seg=SEG):
    return CrossSection.circle(r, seg).translate((x, y))


def rrect(x0, x1, y0, y1, r):
    return CrossSection.square((x1 - x0, y1 - y0)).translate((x0, y0)).offset(-r, JoinType.Round).offset(
        r, JoinType.Round, circular_segments=SEG)


def hull2(*cs):
    return CrossSection.batch_hull(list(cs))


def extrude(cs, z0, z1):
    return cs.extrude(z1 - z0).translate((0, 0, z0))


def union(parts):
    parts = [p for p in parts if p is not None and not p.is_empty()]
    return Manifold.batch_boolean(parts, OpType.Add) if parts else Manifold()


def mat(R, t):
    return np.hstack([np.asarray(R, float), np.asarray(t, float).reshape(3, 1)])


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def apply(m, T):
    """T = (R, t): x' = R x + t."""
    return m.transform(mat(*T))


def compose(A, B):
    """A after B."""
    return (A[0] @ B[0], A[0] @ B[1] + A[1])


def inv(T):
    R, t = T
    return R.T, -R.T @ t


def pt(T, p):
    return T[0] @ np.asarray(p, float) + T[1]


def flip_z(m):
    m = m.rotate((180, 0, 0))
    return m.translate((0, 0, -m.bounding_box()[2]))


def save_stl(m, name, folder=None):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32)
    t = np.asarray(mesh.tri_verts).astype(np.int64)
    tri = v[t]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = (n / np.where(ln == 0, 1, ln)).astype(np.float32)
    rec = np.zeros(len(t), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    path = os.path.join(folder or STL_DIR, name)
    with open(path, "wb") as f:
        f.write(b"NAFSAN HUMANOID R1 - " + name.encode()[:58].ljust(59, b" "))
        f.write(struct.pack("<I", len(t)))
        f.write(rec.tobytes())
    bb = m.bounding_box()
    print(f"  {name:44s} {len(t):7d} tris  {bb[3]-bb[0]:6.1f} x {bb[4]-bb[1]:6.1f} x {bb[5]-bb[2]:5.1f} mm"
          f"  {m.volume()/1000:5.1f} cm3")
    return path


# ============================ SERVO + HORN =================================

def horn_cs(grow=0.0, ang=0.0):
    """Single-arm SG90 horn outline (arm along +x before rotating by ang degrees)."""
    arm = hull2(circle(0, 0, HORN_ROOT_W / 2 + grow), circle(HORN_ARM, 0, HORN_TIP_W / 2 + grow))
    return (arm + circle(0, 0, HORN_HUB_R + grow)).rotate(ang)


def sg90(horn_ang=0.0, horn=True):
    """SG90 in its own frame: shaft = +z through (0,0), case bottom at z = 0, case towards -x.
    Returns list of (name, Manifold)."""
    hw = SV_W / 2
    parts = [("case", box(CASE_X0, CASE_X1, -hw, hw, 0, SV_H)),
             ("flange", box(CASE_CX - FL_L / 2, CASE_CX + FL_L / 2, -hw, hw, FL_Z, FL_Z + FL_T)),
             ("dome", cyl_z(0, 0, SV_H, DOME_TOP, DOME_R)),
             ("spline", cyl_z(0, 0, DOME_TOP, HORN_TOP - HORN_HUB_H, SPLINE_R)),
             ("cable", box(CASE_X0 - 3.0, CASE_X0, -1.6, 1.6, 1.0, 4.0)),
             ("screws", union([cyl_z(x, 0, FL_Z + FL_T, FL_Z + FL_T + 1.4, 1.9) for x in FL_HOLES]))]
    if horn:
        parts.append(("horn", horn_solid(horn_ang)))
    return parts


def horn_solid(horn_ang=0.0):
    return (extrude(circle(0, 0, HORN_HUB_R), HORN_TOP - HORN_HUB_H, HORN_TOP) +
            extrude(horn_cs(0.0), HORN_TOP - HORN_T, HORN_TOP).rotate((0, 0, horn_ang)))


FL_HOLES = (CASE_CX - FL_HOLE / 2, CASE_CX + FL_HOLE / 2)


def servo_body(screws=True):
    return union([m for n, m in sg90(horn=False) if screws or n != "screws"])


# ============================ FRAMES =======================================
# Every servo frame -> robot (or leg) is (R, t).  Joint angles (degrees):
#   hip   +  = the leg turns anticlockwise seen from above (toes to the left)
#   ankle +  = the foot rolls about +x: its LEFT edge goes up
#   arm      = angle from straight down, forward: 0 down, 90 straight forward, 180 straight up

def T_hip_servo(side):
    """Hip servo hangs below the floor, shaft DOWN, case towards +x, ears under the floor."""
    return np.diag([-1.0, 1.0, -1.0]), np.array([HIP_X, SY[side] * HIP_Y, FL_Z])


def hip_horn_ang(yaw):
    return 90.0 - yaw          # horn arm along +y of the leg


def T_leg(side, yaw=0.0):
    """Leg frame -> robot.  Leg frame: origin on the hip axis at the hip horn's top face, z up."""
    return rot_z(yaw), np.array([HIP_X, SY[side] * HIP_Y, Z_HORN])


def T_ankle_servo(side):
    """Ankle servo -> leg frame: shaft forward (+x), case centred on the leg, shaft 5.5 mm outward."""
    if side == "L":
        R = np.array([[0, 0, 1.0], [1, 0, 0], [0, 1, 0]])
    else:
        R = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])
    return R, np.array([X_S0, SY[side] * SHAFT_OFF, Z_ANK])


def ankle_horn_ang(side, roll):
    return (-90.0 if side == "L" else 90.0) + roll      # horn arm points down into the foot


def T_foot(side, roll=0.0):
    """Foot frame -> leg frame: origin on the ankle axis at the ankle horn's top face."""
    return rot_x(roll), np.array([X_H, SY[side] * SHAFT_OFF, Z_ANK])


def T_arm_servo(side):
    """Arm servo from outside through the side wall, shaft outward, case towards +x."""
    if side == "L":
        R = np.array([[-1.0, 0, 0], [0, 0, 1], [0, 1, 0]])
    else:
        R = np.array([[-1.0, 0, 0], [0, 0, -1], [0, -1, 0]])
    return R, np.array([ARM_X, SY[side] * (BY - FL_Z), Z_SH])


def arm_horn_ang(side, a):
    return (-90.0 - a) if side == "L" else (90.0 + a)


def T_arm(side, a=0.0):
    """Arm frame -> robot: origin on the shaft at the arm horn's top face, arm hangs along -z at a = 0,
    the horn side (pocket) is -y for the left arm.  The right arm is the same part turned 180 deg."""
    R = rot_y(-a) if side == "L" else rot_y(-a) @ rot_z(180)
    return R, np.array([ARM_X, SY[side] * ARM_Y, Z_SH])


# ============================ PRINTED PARTS ================================

def _outline(shrink=0.0):
    return rrect(BX0 + shrink, BX1 - shrink, -BY + shrink, BY - shrink, max(1.0, BR - shrink))


def hull_pts(pts):
    return Manifold.hull_points(np.array(pts, float))


def smile_cs():
    """Engraved smile on the face: an arc band, in the (y, z) plane."""
    pts_o, pts_i = [], []
    cy, cz, r_o, r_i = 0.0, 39.0, 15.0, 12.6
    for k in range(25):
        a = math.radians(-145 + 110 * k / 24)          # -145..-35 deg: lower part of a circle
        pts_o.append((cy + r_o * math.cos(a), cz + r_o * math.sin(a)))
        pts_i.append((cy + r_i * math.cos(a), cz + r_i * math.sin(a)))
    poly = pts_o + pts_i[::-1]
    return CrossSection([poly]).offset(0.6, JoinType.Round, circular_segments=16)


@lru_cache(maxsize=None)
def body():
    """The tub: printed floor-down, open at the top."""
    outer = extrude(_outline(), 0, TUB_H)
    inner = extrude(_outline(WALL), FLOOR_T, TUB_H + 1)
    b = outer - inner
    add = []
    # tray ledges along both side walls (45 deg underside, prints without support)
    for s in (1, -1):
        y0 = s * IY
        add.append(hull_pts([(x, y0 + s * 0.3, z) for x in (IX0, IX1) for z in (Z_TRAY - 3.3, Z_TRAY)] +
                            [(x, y0 - s * 3.0, Z_TRAY) for x in (IX0, IX1)]))
    # ribs that take the arm servo ear screws (from the floor up)
    for s in (1, -1):
        for xa, xb in ((ARM_X - 10.6, ARM_X - 6.2), (ARM_X + 17.2, ARM_X + 21.6)):   # around the 2 ear holes
            y_in = s * (IY - 4.0)
            add.append(box(xa, xb, min(y_in, s * (IY + 0.3)), max(y_in, s * (IY + 0.3)), FLOOR_T - 0.1, Z_SH + 4.5))
    # lid screw posts in the corners (cone underside)
    for x, y in POSTS:
        add.append(cyl_z(x, y, TUB_H - 14.0, TUB_H, 3.6))
        add.append(Manifold.cylinder(3.6, 0.4, 3.6, SEG).translate((x, y, TUB_H - 17.6)))
    b = union([b] + [m ^ outer for m in add])
    cut = []
    # hip servo windows + ear screw pilot holes + ankle cable holes
    for side in SIDES:
        R, t = T_hip_servo(side)
        w = SV_W / 2 + SV_FIT
        win = box(CASE_X0 - SV_FIT, CASE_X1 + SV_FIT, -w, w, FL_Z - FLOOR_T - 1, FL_Z + 1)
        cut.append(apply(win, (R, t)))
        for x in FL_HOLES:
            p = pt((R, t), (x, 0, 0))
            cut.append(cyl_z(p[0], p[1], -1, FLOOR_T + 1, PILOT / 2, 24))
        yc = SY[side] * (HIP_Y - 11.0)
        cut.append(extrude(rrect(HIP_X - 4.5, HIP_X + 4.5, yc - 2.8, yc + 2.8, 2.7), -1, FLOOR_T + 1))
    # battery strap slots (16 mm velcro)
    for s in (1, -1):
        yc = s * (IY - 1.9)
        mid = (BATT_X[0] + BATT_X[1]) / 2
        cut.append(extrude(rrect(mid - 8.8, mid + 8.8, yc - 1.3, yc + 1.3, 1.2), -1, FLOOR_T + 1))
    # arm servo windows + pilot holes
    for side in SIDES:
        R, t = T_arm_servo(side)
        w = SV_W / 2 + SV_FIT
        cut.append(apply(box(CASE_X0 - SV_FIT, CASE_X1 + SV_FIT, -w, w, FL_Z - 8, FL_Z + 0.01), (R, t)))
        for x in FL_HOLES:
            p = pt((R, t), (x, 0, FL_Z))
            cut.append(cyl_y(p[0], p[2], -BY - 1 if side == "R" else IY - 6, -IY + 6 if side == "R" else BY + 1,
                             PILOT / 2, 24))
    # HC-SR04 eyes
    for s in (1, -1):
        cut.append(cyl_x(s * SR04_EYE_DY, Z_EYE, IX1 - 1, BX1 + 1, SR04_EYE_R + 0.3))
    # forehead window: the micro:bit display and buttons A / B, above the eyes
    cut.append(box(IX1 - 1.0, BX1 + 1.0, -27.5, 27.5, WIN_Z[0], WIN_Z[1]))
    # smile
    cut.append(_face_engrave(smile_cs()))
    # lid screw holes
    cut += [cyl_z(x, y, TUB_H - 12, TUB_H + 1, M3_TAP / 2, 24) for x, y in POSTS]
    return b - union(cut)


def _face_engrave(cs):
    """cs in the (y, z) plane -> cut ENGRAVE deep into the front face."""
    m = cs.extrude(ENGRAVE + 1.0)                    # along +z
    # (y, z, depth) -> robot: depth along +x into the face from outside: x = BX1 - ENGRAVE + depth
    T = np.array([[0, 0, 1.0], [1, 0, 0], [0, 1, 0]])  # (u, v, w) -> (w, u, v)
    return apply(m, (T, np.array([BX1 - ENGRAVE, 0, 0])))


def roof_badge():
    """NAFSAN / HUMANOID R1, reading from the front (text up = backwards)."""
    try:
        def place(base):
            return lambda u, v: (base - v, u)
        cs = CrossSection([[place(10.0)(u, v) for u, v in c] for c in
                           text3d.text_outline(BRAND, 9.0, "ariblk.ttf", 0.06)[0]], FillRule.NonZero)
        cs = cs + CrossSection([[place(-6.0)(u, v) for u, v in c] for c in
                                text3d.text_outline(MODEL, 5.5, "arialbd.ttf", 0.18)[0]], FillRule.NonZero)
        return cs.translate((0, -6.0))
    except (FileNotFoundError, ValueError, KeyError):
        return None


@lru_cache(maxsize=None)
def lid():
    top = TUB_H + LID_T
    m = extrude(_outline(), TUB_H, top)
    m = union([m] + [cyl_z(x, y, Z_TRAY + TRAY_T, TUB_H + 0.1, 2.5) for x, y in PINS])
    cut = [cyl_z(x, y, TUB_H - 1, top + 1, M3 / 2, 24) for x, y in POSTS]
    cut += [cyl_z(x, y, top - 1.6, top + 1, 3.1, 24) for x, y in POSTS]          # screw head recess
    sx, sy, lx, ly = SWITCH
    cut.append(box(sx - lx / 2, sx + lx / 2, sy - ly / 2, sy + ly / 2, TUB_H - 1, top + 1))
    cut.append(mb_hw.slot_cutter(BOARD_CX, BOARD_CY, Z_BRD, MB_ROT, z_from=TUB_H - 1 - Z_BRD))   # micro:bit top
    badge = roof_badge()
    if badge is not None:
        cut.append(extrude(badge, top - ENGRAVE, top + 1))
    return m - union(cut)


@lru_cache(maxsize=None)
def tray():
    cs = rrect(IX0 + 0.4, IX1 - 0.4, -IY + 0.4, IY - 0.4, BR - WALL - 0.4)
    cs = cs ^ CrossSection.square((TRAY_X1 - IX0 + 5, 2 * IY + 2)).translate((IX0 - 5, -IY - 1))
    m = extrude(cs, Z_TRAY, Z_TRAY + TRAY_T)
    slots = [rrect(-28.0, 11.0, 31.5, 38.5, 3.0), rrect(-9.0, 11.0, -38.5, -31.5, 3.0),
             rrect(-29.5, -20.0, -38.5, -31.5, 3.0), rrect(-26.0, 12.0, -6.0, 6.0, 4.0)]
    slots += [circle(x, y, 4.0) for x, y in POSTS]                       # notches round the lid posts
    for s in slots:
        m = m - extrude(s, Z_TRAY - 1, Z_TRAY + TRAY_T + 1)
    return m


@lru_cache(maxsize=None)
def leg_part():
    """Leg (both sides identical), in the leg frame."""
    top = extrude(rrect(X_S0 - 1.5, XF + FW_T, -LEG_W, LEG_W, 4.0), PLATE_BOT, POCKET)
    zb = Z_ANK - SV_W / 2
    front = box(XF, XF + FW_T, -LEG_W, LEG_W, zb, PLATE_BOT + 0.5)
    sides = [box(X_S0 + 5.0, XF + 0.5, min(s * (LEG_W - 2.4), s * LEG_W), max(s * (LEG_W - 2.4), s * LEG_W),
                 zb, PLATE_BOT + 0.5) for s in (1, -1)]
    # small gussets under the top plate at the back corners
    gus = [hull_pts([(X_S0 - 1.0, s * LEG_W, PLATE_BOT + 0.2), (X_S0 + 5.5, s * LEG_W, PLATE_BOT + 0.2),
                     (X_S0 + 5.5, s * LEG_W, PLATE_BOT - 6.0), (X_S0 - 1.0, s * (LEG_W - 2.4), PLATE_BOT + 0.2),
                     (X_S0 + 5.5, s * (LEG_W - 2.4), PLATE_BOT + 0.2), (X_S0 + 5.5, s * (LEG_W - 2.4), PLATE_BOT - 6.0)])
           for s in (1, -1)]
    m = union([top, front] + sides + gus)
    cut = [extrude(horn_cs(HORN_FIT, 90.0), 0.0, POCKET + 1),          # hip horn pocket (top), arm along +y
           cyl_z(0, 0, PLATE_BOT - 1, POCKET + 1, 1.15),               # horn screw
           cyl_z(0, 0, PLATE_BOT - 1, -1.4, 2.9)]                      # screw head recess (from below)
    # window for the ankle servo case (open at the bottom), ear screw pilot holes
    w = SV_L / 2 + SV_FIT
    cut.append(box(XF - 1, XF + FW_T + 1, -w, w, zb - 1, Z_ANK + SV_W / 2 + SV_FIT))
    for yh in (-FL_HOLE / 2, FL_HOLE / 2):
        cut.append(cyl_x(yh, Z_ANK, XF - 1, XF + FW_T + 1, PILOT / 2, 24))
    # room for the ears behind the front wall
    cut.append(box(XF - FL_T - 0.3, XF + 0.01, -(FL_L / 2 + 0.4), FL_L / 2 + 0.4, zb - 1, Z_ANK + SV_W / 2 + 0.3))
    return m - union(cut)


@lru_cache(maxsize=None)
def foot_part(side="L"):
    """Foot in its own frame (origin on the ankle axis at the horn's top face).  Left foot; the right is its mirror."""
    y0, y1 = SOLE_Y[0] - SHAFT_OFF, SOLE_Y[1] - SHAFT_OFF
    x0, x1 = SOLE_X[0] - X_H, SOLE_X[1] - X_H
    zt = -SOLE_D
    sole = extrude(rrect(x0, x1, y0, y1, 7.0), zt - SOLE_T, zt)
    # tab: carries the horn pocket on its back face, wider at the sole
    tab = hull_pts([(x, y, z) for x in (-POCKET, 3.0) for y, z in
                    ((-8.0, 7.5), (8.0, 7.5), (-9.5, 4.0), (9.5, 4.0), (-13.0, zt - 0.5), (13.0, zt - 0.5))])
    ribs = [hull_pts([(x, y, z) for y in (s * 8.0, s * 11.0) for x, z in ((2.9, zt - 0.5), (2.9, -4.0), (9.0, zt - 0.5))])
            for s in (1, -1)]
    m = union([sole, tab] + ribs)
    # horn pocket on the back face, horn arm pointing down (-z); horn screw from the front
    cut = [_x_pocket(), cyl_x(0, 0, -POCKET - 1, 4.0, 1.15), cyl_x(0, 0, 1.4, 4.0, 2.9)]
    m = m - union(cut)
    if side == "R":
        m = m.mirror((0, 1, 0))
    return m


def _x_pocket():
    """Horn pocket in a face normal to x, from x = -POCKET-1 .. 0, horn arm pointing down (-z)."""
    m = extrude(horn_cs(HORN_FIT), 0.0, POCKET + 1.0)      # along +z, arm along +x
    # (u, v, w) -> (x, y, z) = (-w, -v, -u): w (extrusion) -> -x, arm u -> -z
    T = np.array([[0, 0, -1.0], [0, -1, 0], [-1, 0, 0]])
    return apply(m, (T, np.zeros(3)))


@lru_cache(maxsize=None)
def arm_part():
    """Arm in its own frame: lies in the x-z plane, hangs along -z, pocket on the -y (body) side."""
    def yslab(cs, y0, y1):
        # cs in the (x, z) plane -> slab from y0 to y1
        m = cs.extrude(y1 - y0)                      # along +z
        T = np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]])   # (u, v, w) -> (u, -w, v)
        return apply(m, (T, np.array([0, y1, 0])))
    shape = (hull2(circle(0, 0, 9.5), circle(0, -30.0, 6.0)) + hull2(circle(0, -30.0, 6.0), circle(0, -ARM_L, 6.5)) +
             circle(0, -ARM_L, 8.5))
    m = yslab(shape, -POCKET, ARM_T)
    # pocket: horn arm along -z, open towards -y
    pk = extrude(horn_cs(HORN_FIT), 0.0, POCKET + 1.0)   # along +z, arm along +x
    T = np.array([[0, 1.0, 0], [0, 0, -1], [-1, 0, 0]])  # u -> -z, v -> x, w -> -y
    pk = apply(pk, (T, np.zeros(3)))
    cut = [pk, cyl_y(0, 0, -POCKET - 1, ARM_T + 1, 1.15), cyl_y(0, 0, 1.4, ARM_T + 1, 2.9)]
    return m - union(cut)


# ============================ HARDWARE (for tests and pictures) ============

@lru_cache(maxsize=None)
def hw_static():
    """Bought parts that do not move, in robot coordinates: list of (group, Manifold)."""
    H = []
    bl, bw, bh = BATT
    H.append(("battery", box(BATT_X[0], BATT_X[1], -bl / 2, bl / 2, FLOOR_T, FLOOR_T + bw)))
    H.append(("buck", box(-8.0, 14.0, -8.5, 8.5, FLOOR_T, FLOOR_T + 6.0)))
    H.append(("board", union([m for _, m in mb_hw.parts(BOARD_CX, BOARD_CY, Z_BRD, MB_ROT)])))
    H.append(("tray", tray()))
    pcb_l, pcb_h, pcb_t = SR04_PCB
    sr = [box(SR04_X - pcb_t, SR04_X, -pcb_l / 2, pcb_l / 2, Z_SR, Z_SR + pcb_h),
          box(SR04_BACK, SR04_X - pcb_t, -16, 16, Z_SR + 2, Z_SR + pcb_h - 2),           # back chips
          box(SR04_X - pcb_t - 3.2, SR04_X - pcb_t, -5.1, 5.1, Z_SR - 17, Z_SR - 2)]     # pins + plugs (down)
    for sy in (1, -1):
        sr.append(cyl_x(sy * SR04_EYE_DY, Z_EYE, SR04_X, SR04_X + SR04_EYE_L, SR04_EYE_R))
    H.append(("sr04", union(sr)))
    sx, sy, lx, ly = SWITCH
    top = TUB_H + LID_T
    H.append(("switch", box(sx - lx / 2 + 0.3, sx + lx / 2 - 0.3, sy - ly / 2 + 0.3, sy + ly / 2 - 0.3, top - 17, top) +
              box(sx - lx / 2 - 1.5, sx + lx / 2 + 1.5, sy - ly / 2 - 1.5, sy + ly / 2 + 1.5, top, top + 2)))
    H.append(("lid_screws", union([cyl_z(x, y, TUB_H - 7.0, top - 1.6, 1.5) + cyl_z(x, y, top - 1.6, top + 0.4, 2.75)
                                   for x, y in POSTS])))
    for side in SIDES:
        H.append((f"hipservo_{side}", apply(servo_body(), T_hip_servo(side))))
        H.append((f"armservo_{side}", apply(servo_body(), T_arm_servo(side))))
    return H


@lru_cache(maxsize=None)
def board_detail():
    """The micro:Driver + micro:bit in true colours, for the pictures: list of (Manifold, colour)."""
    col = mb_hw.colours()
    return [(m, col[k]) for k, m in mb_hw.parts(BOARD_CX, BOARD_CY, Z_BRD, MB_ROT)]


def leg_assembly(side, yaw=0.0, roll=0.0, ankle_servo=True):
    """Moving parts of one leg in robot coordinates: dict name -> Manifold."""
    Tl = T_leg(side, yaw)
    Ta = compose(Tl, T_ankle_servo(side))
    Tf = compose(Tl, T_foot(side, roll))
    out = {"hiphorn": apply(horn_solid(hip_horn_ang(yaw)), T_hip_servo(side)),
           "leg": apply(leg_part(), Tl),
           "foot": apply(foot_part(side), Tf)}
    if ankle_servo:
        out["ankleservo"] = apply(servo_body(), Ta)
        out["anklehorn"] = apply(horn_solid(ankle_horn_ang(side, roll)), Ta)
    return out


def arm_assembly(side, a=0.0):
    return {"armhorn": apply(horn_solid(arm_horn_ang(side, a)), T_arm_servo(side)),
            "arm": apply(arm_part(), T_arm(side, a))}


# sole outline points (foot frame) - used for ground contact in the tests and the animation
def sole_points(side, n_side=6):
    y0, y1 = SOLE_Y[0] - SHAFT_OFF, SOLE_Y[1] - SHAFT_OFF
    x0, x1 = SOLE_X[0] - X_H, SOLE_X[1] - X_H
    z = -SOLE_D - SOLE_T
    r = 7.0
    pts = []
    for (cx, cy, a0) in ((x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90), (x0 + r, y0 + r, 180), (x1 - r, y0 + r, 270)):
        for k in range(n_side):
            a = math.radians(a0 + 90 * k / (n_side - 1))
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a), z))
    p = np.array(pts)
    if side == "R":
        p[:, 1] *= -1
    return p


def foot_frame(side, yaw=0.0, roll=0.0):
    """Foot frame -> robot."""
    return compose(T_leg(side, yaw), T_foot(side, roll))


def sole_world(side, yaw=0.0, roll=0.0):
    R, t = foot_frame(side, yaw, roll)
    return sole_points(side) @ R.T + t


# ============================ MASS / CENTRE OF MASS ========================
PLA = 1.24e-3 * 0.75          # g per mm3 of model volume (thin walls print almost solid; ~75 % on average)
MASS = {"battery": 105.0, "buck": 4.0, "board": 30.0, "sr04": 9.0, "switch": 2.0,
        "lid_screws": 2.0, "servo": 9.4}


def centroid(m):
    v, t = mesh_arrays(m)
    tri = v[t]
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    vol = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
    return ((a + b + c) / 4.0 * vol[:, None]).sum(0) / vol.sum()


@lru_cache(maxsize=None)
def mass_model():
    """(static mass, static moment) + local (mass, centroid) of every moving part."""
    tot, mom = 0.0, np.zeros(3)
    for n, m in hw_static():
        g = m.volume() * PLA if n == "tray" else MASS["servo"] if "servo" in n else MASS.get(n, 1.0)
        tot += g
        mom += g * centroid(m)
    for m in (body(), lid()):
        g = m.volume() * PLA
        tot += g
        mom += g * centroid(m)
    loc = {"leg": (leg_part().volume() * PLA, centroid(leg_part())),
           "ankleservo": (MASS["servo"], centroid(servo_body())),
           "arm": (arm_part().volume() * PLA, centroid(arm_part()))}
    for side in SIDES:
        loc["foot" + side] = (foot_part(side).volume() * PLA, centroid(foot_part(side)))
    return tot, mom, loc


def centre_of_mass(pose=None):
    """Centre of mass of the whole robot (robot frame) for a pose {hipL, ankL, armL, ...} in degrees."""
    pose = pose or {}
    tot, mom, loc = mass_model()
    mom = mom.copy()
    for side in SIDES:
        Tl = T_leg(side, pose.get("hip" + side, 0.0))
        for key, T in (("leg", Tl), ("ankleservo", compose(Tl, T_ankle_servo(side))),
                       ("foot" + side, compose(Tl, T_foot(side, pose.get("ank" + side, 0.0)))),
                       ("arm", T_arm(side, pose.get("arm" + side, 0.0)))):
            g, c = loc[key]
            tot += g
            mom += g * pt(T, c)
    return mom / tot, tot


# ============================ RENDERING ====================================

def mesh_arrays(m):
    mesh = m.to_mesh()
    return np.asarray(mesh.vert_properties)[:, :3].astype(np.float64), np.asarray(mesh.tri_verts)


LAST_VIEW = {}


def project(pts):
    """3D points -> pixel coordinates in the image written by the last render()."""
    v = LAST_VIEW
    p = np.atleast_2d(np.asarray(pts, float))
    x = (p @ v["r"]) * v["scale"] + v["off"][0]
    y = v["H"] - ((p @ v["u"]) * v["scale"] + v["off"][1])
    return np.stack([x, y], axis=-1)


def render(items, path, az=-35, el=28, W=1400, Hh=1000, bg=(244, 246, 250), fill=0.9, px_per_mm=None, margin=20):
    """items: list of (Manifold, rgb). Small z-buffer rasteriser -> PNG (no extra packages).
    With px_per_mm the view is drawn to an exact scale and the image is sized to fit
    (used for the 2D design sheet). Returns (width, height, px_per_mm)."""
    V, C = [], []
    for m, col in items:
        if m.is_empty():
            continue
        v, t = mesh_arrays(m)
        V.append(v[t])
        C.append(np.tile(np.array(col, float), (len(t), 1)))
    tri, col = np.concatenate(V), np.concatenate(C)
    a, e = math.radians(az), math.radians(el)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    r = np.cross([0, 0, 1.0], d)
    r /= np.linalg.norm(r)
    u = np.cross(d, r)
    P = np.stack([tri @ r, tri @ u, tri @ d], axis=-1)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    light = np.array([0.35, -0.45, 0.82]) + d * 0.6
    light /= np.linalg.norm(light)
    shade = 0.35 + 0.55 * np.abs(n @ light) + 0.10 * np.abs(n @ d)
    mn, mx = P[..., :2].reshape(-1, 2).min(0), P[..., :2].reshape(-1, 2).max(0)
    if px_per_mm:
        scale = px_per_mm
        W = int(round((mx[0] - mn[0]) * scale)) + 2 * margin
        Hh = int(round((mx[1] - mn[1]) * scale)) + 2 * margin
    else:
        scale = fill * min(W / (mx[0] - mn[0]), Hh / (mx[1] - mn[1]))
    off = np.array([W, Hh]) / 2 - (mn + mx) / 2 * scale
    LAST_VIEW.update(r=r, u=u, d=d, scale=scale, off=off, W=W, H=Hh)
    S = P.copy()
    S[..., 0] = P[..., 0] * scale + off[0]
    S[..., 1] = Hh - (P[..., 1] * scale + off[1])
    zbuf = np.full((Hh, W), -1e9)
    img = np.zeros((Hh, W, 3))
    img[:] = bg
    for i in np.argsort(-S[..., 2].mean(1)):
        (x0, y0, z0), (x1, y1, z1), (x2, y2, z2) = S[i]
        xmin, xmax = int(max(0, math.floor(min(x0, x1, x2)))), int(min(W - 1, math.ceil(max(x0, x1, x2))))
        ymin, ymax = int(max(0, math.floor(min(y0, y1, y2)))), int(min(Hh - 1, math.ceil(max(y0, y1, y2))))
        if xmax < xmin or ymax < ymin:
            continue
        den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(den) < 1e-9:
            continue
        X, Y = np.meshgrid(np.arange(xmin, xmax + 1) + 0.5, np.arange(ymin, ymax + 1) + 0.5)
        w0 = ((y1 - y2) * (X - x2) + (x2 - x1) * (Y - y2)) / den
        w1 = ((y2 - y0) * (X - x2) + (x0 - x2) * (Y - y2)) / den
        w2 = 1 - w0 - w1
        inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        if not inside.any():
            continue
        z = w0 * z0 + w1 * z1 + w2 * z2
        sub = zbuf[ymin:ymax + 1, xmin:xmax + 1]
        upd = inside & (z > sub)
        if upd.any():
            sub[upd] = z[upd]
            img[ymin:ymax + 1, xmin:xmax + 1][upd] = col[i] * shade[i]
    edge = np.zeros_like(zbuf, bool)
    for dy, dx in ((0, 1), (1, 0)):
        edge |= np.abs(zbuf - np.roll(np.roll(zbuf, dy, 0), dx, 1)) > 2.5
    img[edge] *= 0.35
    img = np.clip(img, 0, 255).astype(np.uint8)
    raw = b"".join(b"\x00" + img[y].tobytes() for y in range(Hh))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", W, Hh, 8, 2, 0, 0, 0)) +
                chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))
    print("  image", os.path.relpath(path, ROOT))
    return W, Hh, scale


ORANGE, DARK, GREY, BLUE, BLACK, GREEN, WHITE = (255, 120, 20), (55, 60, 72), (200, 205, 214), (40, 110, 200), \
    (35, 35, 38), (30, 140, 80), (240, 240, 240)
HW_COL = {"battery": (60, 120, 200), "buck": GREEN, "board": (20, 90, 160),
          "sr04": (30, 100, 190), "switch": BLACK, "lid_screws": GREY, "tray": DARK}
EYE_SILVER = (215, 220, 228)


def hw_colour(g):
    return HW_COL.get(g, BLUE if "servo" in g else GREY)


def assembly_items(pose=None, shell=True, lid_on=True):
    """pose: {hipL, hipR, ankL, ankR, armL, armR} in degrees (missing = neutral; arms default down)."""
    pose = pose or {}
    items = []
    if shell:
        items.append((body(), ORANGE))
    if lid_on and shell:
        items.append((lid(), DARK))
    for g, m in hw_static():
        if g in ("switch", "lid_screws") and not (lid_on and shell):
            continue
        if g == "board":
            items += board_detail()
            continue
        items.append((m, hw_colour(g)))
        if g == "sr04":                                  # silver ultrasonic cans with a dark mesh face
            for sy in (1, -1):
                items.append((cyl_x(sy * SR04_EYE_DY, Z_EYE, SR04_X + 0.05, SR04_X + SR04_EYE_L + 0.05,
                                    SR04_EYE_R + 0.05), EYE_SILVER))
                items.append((cyl_x(sy * SR04_EYE_DY, Z_EYE, SR04_X + SR04_EYE_L - 0.6, SR04_X + SR04_EYE_L + 0.15,
                                    SR04_EYE_R - 1.2), (60, 62, 66)))
    for side in SIDES:
        la = leg_assembly(side, pose.get("hip" + side, 0.0), pose.get("ank" + side, 0.0))
        for n, m in la.items():
            items.append((m, {"leg": DARK, "foot": ORANGE, "ankleservo": BLUE}.get(n, WHITE)))
        aa = arm_assembly(side, pose.get("arm" + side, 0.0))
        items += [(aa["armhorn"], WHITE), (aa["arm"], ORANGE)]
    return items


def main():
    os.makedirs(STL_DIR, exist_ok=True)
    os.makedirs(IMG_DIR, exist_ok=True)
    print("Parts (print orientation):")
    save_stl(body(), "01_body.stl")
    save_stl(flip_z(lid()), "02_lid_top_down.stl")
    save_stl(tray().translate((0, 0, -Z_TRAY)), "03_tray.stl")
    save_stl(flip_z(leg_part()), "04_leg_x2.stl")
    for side in SIDES:
        f = foot_part(side)
        save_stl(f.translate((0, 0, -f.bounding_box()[2])), f"05_foot_{side}.stl")
    a = arm_part().rotate((-90, 0, 0))
    save_stl(a.translate((0, 0, -a.bounding_box()[2])), "06_arm_x2.stl")
    com, mass = centre_of_mass()
    print(f"Ankle axis {Z_ANK_W:.1f} mm, ground {Z_GROUND:.1f} mm below the floor; height "
          f"{TUB_H + LID_T - Z_GROUND:.0f} mm; mass about {mass:.0f} g, centre of mass "
          f"({com[0]:.1f}, {com[1]:.1f}, {com[2]:.1f})")
    print("Pictures:")
    render(assembly_items(), os.path.join(IMG_DIR, "humanoid_iso.png"), az=-35, el=18)
    render(assembly_items(), os.path.join(IMG_DIR, "humanoid_front.png"), az=0, el=6)
    render(assembly_items(shell=False), os.path.join(IMG_DIR, "humanoid_inside.png"), az=-140, el=30)
    wave = {"armR": 165.0, "armL": 10.0}
    render(assembly_items(wave), os.path.join(IMG_DIR, "humanoid_waving.png"), az=-25, el=12)
    walk = {"hipL": 20, "hipR": 20, "ankL": 18, "ankR": 18, "armL": 35, "armR": 0}
    render(assembly_items(walk), os.path.join(IMG_DIR, "humanoid_walking_pose.png"), az=-60, el=12)


if __name__ == "__main__":
    main()
