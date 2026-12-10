#!/usr/bin/env python3
"""NAFSAN HUMANOID R1 - 3D animation video (parts fly in, walking, turning, moonwalk, wave, dance, auto avoid).

The joints are driven by firmware_sim.py - a line-by-line Python copy of the micro:bit program (same moves,
same key frames, same 50 Hz tick) - and the body is placed on the floor by biped_sim.py (quasi-static
physics: it rocks onto the foot that carries the weight; feet that carry weight do not slide). So the
video shows what the real robot does.

Run:  python animate.py              -> ../Images/humanoid_animation.mp4 (+ a short GIF preview)
      python animate.py --test       -> a few still frames in ../Images/anim_test/
Needs manifold3d, numpy, pillow and ffmpeg on the PATH.
"""
import math
import multiprocessing as mp
import os
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import humanoid_generator as g          # noqa: E402
import firmware_sim as fw               # noqa: E402
import biped_sim as bs                  # noqa: E402

FPS = 30
W, H = 1280, 720
SS = 2                                 # supersampling
OUT_MP4 = os.path.join(g.IMG_DIR, "humanoid_animation.mp4")
OUT_GIF = os.path.join(g.IMG_DIR, "humanoid_animation_preview.gif")
FRAMES = os.path.join(g.HERE, "_frames")
BG_TOP, BG_BOT = np.array([226, 233, 242.0]), np.array([246, 248, 251.0])
TILE = 100.0
TILE_A, TILE_B = (262, 268, 276), (288, 290, 294)
ACCENT = (230, 81, 0)
INK = (38, 50, 56)
FONT_B = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_R = r"C:\Windows\Fonts\segoeui.ttf"
TICK = fw.TICK
AVOID_CM = fw.AVOID_CM

# ============================================================================ script
# (time s, command)   - what the phone app sends
T_INTRO = 5.0
COMMANDS = [(5.0, "F"), (11.6, "L"), (15.4, "Y"), (19.6, "S"), (20.2, "W"), (23.2, "U"), (25.6, "E"),
            (35.8, "A"), (47.0, "M")]
T_OUTRO, T_END = 47.6, 51.0
# (start s, key chip, title, sub line)
CAPTIONS = [(5.0, "F", "Walk forward", "the ankles rock it from foot to foot, the hips swing the legs"),
            (11.6, "L", "Turn on the spot", "the hips twist in opposite directions"),
            (15.4, "Y", "Moonwalk", "Y = to the left, T = to the right"),
            (20.2, "W", "Wave hello", ""),
            (23.2, "U", "Hands up", ""),
            (25.6, "E", "Dance", "twist, swing, bounce"),
            (35.8, "A", "Auto avoid", "the HC-SR04 eyes see the wall: it backs off and turns"),
            (47.0, None, None, None)]
# camera key frames: (time s, azimuth deg, elevation deg, px per mm)
CAM = [(0.0, -60, 24, 2.3), (3.0, -45, 20, 2.6), (4.6, -35, 16, 3.1), (5.5, -40, 14, 3.0), (11.0, -80, 14, 2.9),
       (15.0, -20, 16, 3.0), (19.5, -10, 10, 3.3), (25.0, -25, 12, 3.3), (30.0, -55, 14, 3.2), (35.5, -40, 18, 3.0),
       (37.0, -110, 22, 2.1), (46.0, -150, 24, 2.2), (48.0, -170, 22, 2.8), (51.0, -230, 20, 2.8)]
# intro: parts fly in.  group -> (offset in the body frame, start time)
FLY_DUR = 0.75


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def fly_offsets():
    off = {"body": (np.zeros(3), 0.0),
           "hipservos": (np.array([0, 0, -70.0]), 0.5),
           "inside": (np.array([0, 0, 140.0]), 0.9),
           "armservos": (np.array([0, 0, 0.0]), 1.3),
           "sr04": (np.array([150, 0, 0.0]), 1.7),
           "tray": (np.array([0, 0, 120.0]), 2.1),
           "legs": (np.array([0, 0, -80.0]), 2.5),
           "feet": (np.array([60, 0, -90.0]), 2.9),
           "arms": (np.array([0, 0, 0.0]), 3.2),
           "lid": (np.array([0, 0, 120.0]), 3.6)}
    return off


SIDE_FLY = {"armservos": 70.0, "arms": 110.0}      # these come in from the sides


def ease_io(s):
    s = clamp(s, 0, 1)
    return s * s * (3 - 2 * s)


def offset_at(t, off, side=None, grp=None):
    vec, t0 = off
    if grp in SIDE_FLY:
        vec = np.array([0, g.SY[side] * SIDE_FLY[grp], 0.0])
    return vec * (1 - ease_io((t - t0) / FLY_DUR))


# ============================================================================ geometry
def tri(m):
    v, t = g.mesh_arrays(m)
    return v[t]


def xf(tris, T):
    R, t = T
    return tris @ np.asarray(R).T + t


def RZ(deg):
    return (g.rot_z(deg), np.zeros(3))


class Model:
    def __init__(self):
        sh = dict(g.hw_static())
        self.static = {"body": [(tri(g.body()), g.ORANGE)],
                       "lid": [(tri(g.lid()), g.DARK), (tri(sh["switch"]), g.BLACK), (tri(sh["lid_screws"]), g.GREY)],
                       "inside": [(tri(sh[n]), g.hw_colour(n)) for n in ("battery", "buck")],
                       "tray": [(tri(sh["tray"]), g.DARK)] + [(tri(m), c) for m, c in g.board_detail()],
                       "sr04": [(tri(sh["sr04"]), g.hw_colour("sr04"))]}
        for sy in (1, -1):
            self.static["sr04"] += [
                (tri(g.cyl_x(sy * g.SR04_EYE_DY, g.Z_EYE, g.SR04_X + 0.05, g.SR04_X + g.SR04_EYE_L + 0.05,
                             g.SR04_EYE_R + 0.05, 32)), g.EYE_SILVER),
                (tri(g.cyl_x(sy * g.SR04_EYE_DY, g.Z_EYE, g.SR04_X + g.SR04_EYE_L - 0.6, g.SR04_X + g.SR04_EYE_L + 0.15,
                             g.SR04_EYE_R - 1.2, 32)), (60, 62, 66))]
        self.servo_side = {(grp, s): [(tri(sh[f"{grp[:-1]}_{s}"]), g.BLUE)] for grp in ("hipservos", "armservos")
                           for s in g.SIDES}
        self.horn = tri(g.horn_solid(0.0))
        self.sv = tri(g.servo_body())
        self.leg = tri(g.leg_part())
        self.foot = {s: tri(g.foot_part(s)) for s in g.SIDES}
        self.arm = tri(g.arm_part())

    def moving(self, side, hip, ank, arm):
        Tl = g.T_leg(side, hip)
        Ta = g.compose(Tl, g.T_ankle_servo(side))
        Wh = (240, 240, 240)
        return {"legs": [(xf(self.horn, g.compose(g.T_hip_servo(side), RZ(g.hip_horn_ang(hip)))), Wh),
                         (xf(self.leg, Tl), g.DARK), (xf(self.sv, Ta), g.BLUE)],
                "feet": [(xf(self.horn, g.compose(Ta, RZ(g.ankle_horn_ang(side, ank)))), Wh),
                         (xf(self.foot[side], g.compose(Tl, g.T_foot(side, ank))), g.ORANGE)],
                "arms": [(xf(self.horn, g.compose(g.T_arm_servo(side), RZ(g.arm_horn_ang(side, arm)))), Wh),
                         (xf(self.arm, g.T_arm(side, arm)), g.ORANGE)]}

    def robot(self, joints, pose, t=None):
        """World triangles of the whole robot. pose = (R, t) body -> world."""
        offs = fly_offsets() if t is not None and t < 4.6 else None
        items = []
        for n, lst in self.static.items():
            d = offset_at(t, offs[n]) if offs else 0.0
            items += [(tr + d, c) for tr, c in lst]
        for (grp, s), lst in self.servo_side.items():
            d = offset_at(t, offs[grp], s, grp) if offs else 0.0
            items += [(tr + d, c) for tr, c in lst]
        for i, s in enumerate(g.SIDES):
            parts = self.moving(s, joints[i], joints[2 + i], joints[4 + i])
            for grp, lst in parts.items():
                d = offset_at(t, offs[grp], s, grp) if offs else 0.0
                items += [(tr + d, c) for tr, c in lst]
        return [(xf(tr, pose), c) for tr, c in items]


# ============================================================================ simulation
class Wall:
    def __init__(self, p, heading):
        self.p, self.n = np.asarray(p, float), np.array([-math.cos(heading), -math.sin(heading), 0.0])

    def distance_cm(self, sensor, dirv):
        cosang = -float(np.dot(dirv, self.n))
        if cosang < math.cos(math.radians(15)):
            return 400
        d = float(np.dot(sensor - self.p, self.n)) / cosang
        return d / 10.0 if d > 0 else 400

    def tris(self, wlen=560.0, thick=30.0, hgt=150.0):
        c = self.p - self.n * thick / 2
        b = g.box(-thick / 2, thick / 2, -wlen / 2, wlen / 2, 0, hgt)
        ang = math.degrees(math.atan2(self.n[1], self.n[0]))
        return xf(tri(b), (g.rot_z(ang), np.array([c[0], c[1], 0.0])))


def simulate():
    """Run the firmware at 50 Hz and the biped physics; returns per-tick joints, body pose and the wall."""
    f, b = fw.Firmware(), bs.Biped()
    cmds = sorted(COMMANDS)
    ci = 0
    ticks, wall = [], None
    n = int(T_END * 1000 / TICK) + 2
    dist = 400
    for k in range(n):
        tnow = k * TICK / 1000.0
        while ci < len(cmds) and cmds[ci][0] <= tnow + 1e-9:
            c = cmds[ci][1]
            f.handle(c)
            if c == "A":                    # place a wall straight ahead
                hd = np.array([math.cos(b.yaw), math.sin(b.yaw)])
                wall = Wall((*(b.xy + hd * 330.0), 0.0), b.yaw)
            ci += 1
        j = f.tick(dist) if tnow >= T_INTRO else list(fw.HOME)
        R, t = b.step(j)
        if wall is not None:
            sensor = R @ np.array([g.BX1 + g.SR04_EYE_L, 0, g.Z_EYE]) + t
            dist = wall.distance_cm(sensor, R @ np.array([1.0, 0, 0]))
        ticks.append(dict(j=j, R=R.copy(), t=t.copy(), beep=any(abs(x - f.now) < 150 for x in f.beeps),
                          dist=dist, mode=f.mode, fallen=b.fallen))
    return ticks, wall


# ============================================================================ camera + raster
def cam_at(t):
    for (t0, a0, e0, s0), (t1, a1, e1, s1) in zip(CAM, CAM[1:]):
        if t <= t1:
            s = ease_io((t - t0) / (t1 - t0))
            return a0 + (a1 - a0) * s, e0 + (e1 - e0) * s, s0 + (s1 - s0) * s
    return CAM[-1][1:]


def camera_centres(ticks, wall):
    """Smoothly follow the robot (and frame the wall in the avoid scene)."""
    out, c, yaw, last = [], None, 0.0, 0.0
    for k, tk in enumerate(ticks):
        t = k * TICK / 1000.0
        raw = math.atan2(tk["R"][1, 0], tk["R"][0, 0])
        raw += round((last - raw) / (2 * math.pi)) * 2 * math.pi       # unwrap
        last = raw
        yaw += (raw - yaw) * 0.02                                      # the camera turns slowly with the robot
        target = np.array([tk["t"][0], tk["t"][1], 62.0])
        if t < 4.2:                         # intro: lift the view a little for the title card
            target = target + np.array([0, 0, -18.0 * (1 - ease_io((t - 3.0) / 1.2))])
        if wall is not None and 35.8 <= t <= 47.0:
            target = target * 0.65 + np.array([wall.p[0], wall.p[1], 62.0]) * 0.35
        c = target if c is None else c + (target - c) * 0.05
        out.append((c, math.degrees(yaw)))
    return out


def raster(items, az, el, scale, centre, Wp, Hp):
    tris = np.concatenate([t for t, _ in items])
    cols = np.concatenate([np.tile(np.array(c, float), (len(t), 1)) for t, c in items])
    a, e = math.radians(az), math.radians(el)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    r = np.cross([0, 0, 1.0], d)
    r /= np.linalg.norm(r)
    u = np.cross(d, r)
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.maximum(np.linalg.norm(nrm, axis=1), 1e-12)
    nrm /= ln[:, None]
    keep = nrm @ d > 1e-6                       # back-face culling (closed meshes)
    tris, cols, nrm = tris[keep], cols[keep], nrm[keep]
    light = np.array([0, 0, 0.82]) + 0.4 * r + d * 0.6        # moves with the camera: same look from every side
    light /= np.linalg.norm(light)
    shade = 0.35 + 0.55 * np.abs(nrm @ light) + 0.10 * np.abs(nrm @ d)
    col = cols * shade[:, None]
    P = np.stack([tris @ r, tris @ u, tris @ d], axis=-1)
    off = np.array([Wp / 2 - float(centre @ r) * scale, Hp / 2 - float(centre @ u) * scale])
    S = np.empty_like(P)
    S[..., 0] = P[..., 0] * scale + off[0]
    S[..., 1] = Hp - (P[..., 1] * scale + off[1])
    S[..., 2] = P[..., 2]
    x0, y0 = np.floor(S[..., 0].min(1)), np.floor(S[..., 1].min(1))
    x1, y1 = np.ceil(S[..., 0].max(1)), np.ceil(S[..., 1].max(1))
    vis = (x1 >= 0) & (y1 >= 0) & (x0 < Wp) & (y0 < Hp)
    S, col, x0, y0, x1, y1 = S[vis], col[vis], x0[vis], y0[vis], x1[vis], y1[vis]
    zbuf = np.full(Hp * Wp, -1e9)
    img = np.zeros((Hp * Wp, 3))
    bw = np.maximum(x1 - x0, y1 - y0)
    for lo, hi in ((0, 4), (4, 8), (8, 16), (16, 32)):          # small triangles, all at once
        sel = np.nonzero((bw > lo) & (bw <= hi) | ((lo == 0) & (bw <= 0)))[0]
        for ch in np.array_split(sel, max(1, len(sel) * (hi + 1) ** 2 // 1_500_000 + 1)):
            if len(ch) == 0:
                continue
            gx, gy = np.meshgrid(np.arange(hi + 1), np.arange(hi + 1))
            px = x0[ch, None] + gx.ravel()[None] + 0.5
            py = y0[ch, None] + gy.ravel()[None] + 0.5
            Sx, Sy, Sz = S[ch, :, 0], S[ch, :, 1], S[ch, :, 2]
            den = (Sy[:, 1] - Sy[:, 2]) * (Sx[:, 0] - Sx[:, 2]) + (Sx[:, 2] - Sx[:, 1]) * (Sy[:, 0] - Sy[:, 2])
            ok = np.abs(den) > 1e-9
            den = np.where(ok, den, 1.0)[:, None]
            w0 = ((Sy[:, 1, None] - Sy[:, 2, None]) * (px - Sx[:, 2, None]) + (Sx[:, 2, None] - Sx[:, 1, None]) * (py - Sy[:, 2, None])) / den
            w1 = ((Sy[:, 2, None] - Sy[:, 0, None]) * (px - Sx[:, 2, None]) + (Sx[:, 0, None] - Sx[:, 2, None]) * (py - Sy[:, 2, None])) / den
            w2 = 1 - w0 - w1
            inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6) & ok[:, None] & \
                     (px >= 0) & (px < Wp) & (py >= 0) & (py < Hp)
            z = w0 * Sz[:, 0, None] + w1 * Sz[:, 1, None] + w2 * Sz[:, 2, None]
            ti = np.broadcast_to(ch[:, None], px.shape)[inside]
            pix = (py[inside].astype(np.int64)) * Wp + px[inside].astype(np.int64)
            zz = z[inside]
            o = np.lexsort((zz, pix))                 # per pixel, nearest last
            pix, zz, ti = pix[o], zz[o], ti[o]
            last = np.ones(len(pix), bool)
            last[:-1] = pix[1:] != pix[:-1]
            pix, zz, ti = pix[last], zz[last], ti[last]
            upd = zz > zbuf[pix]
            zbuf[pix[upd]] = zz[upd]
            img[pix[upd]] = col[ti[upd]]
    zb2, im2 = zbuf.reshape(Hp, Wp), img.reshape(Hp, Wp, 3)
    for i in np.nonzero(bw > 32)[0]:                              # big triangles one by one
        (ax, ay, az_), (bx, by, bz), (cx, cy, cz) = S[i]
        xa, xb = int(max(0, x0[i])), int(min(Wp - 1, x1[i]))
        ya, yb = int(max(0, y0[i])), int(min(Hp - 1, y1[i]))
        if xb < xa or yb < ya:
            continue
        den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(den) < 1e-9:
            continue
        X, Y = np.meshgrid(np.arange(xa, xb + 1) + 0.5, np.arange(ya, yb + 1) + 0.5)
        w0 = ((by - cy) * (X - cx) + (cx - bx) * (Y - cy)) / den
        w1 = ((cy - ay) * (X - cx) + (ax - cx) * (Y - cy)) / den
        w2 = 1 - w0 - w1
        inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        if not inside.any():
            continue
        z = w0 * az_ + w1 * bz + w2 * cz
        sub = zb2[ya:yb + 1, xa:xb + 1]
        upd = inside & (z > sub)
        sub[upd] = z[upd]
        im2[ya:yb + 1, xa:xb + 1][upd] = col[i]
    empty = zb2 < -1e8
    grad = (BG_TOP[None, :] + (BG_BOT - BG_TOP)[None, :] * np.linspace(0, 1, Hp)[:, None])
    im2[empty] = np.broadcast_to(grad[:, None, :], (Hp, Wp, 3))[empty]
    edge = np.zeros_like(empty)
    for dy, dx in ((0, 1), (1, 0)):
        edge |= np.abs(zb2 - np.roll(np.roll(zb2, dy, 0), dx, 1)) > 2.5
    im2[edge] *= 0.35
    return np.clip(im2, 0, 255).astype(np.uint8), (r, u, scale, off)


def floor_tris(centre, reach=760.0):
    """Checkered floor tiles (top faces only) around the camera centre, plus a soft shadow."""
    out_a, out_b = [], []
    i0, i1 = int(math.floor((centre[0] - reach) / TILE)), int(math.ceil((centre[0] + reach) / TILE))
    j0, j1 = int(math.floor((centre[1] - reach) / TILE)), int(math.ceil((centre[1] + reach) / TILE))
    for i in range(i0, i1):
        for j in range(j0, j1):
            xa, xb, ya, yb = i * TILE, (i + 1) * TILE, j * TILE, (j + 1) * TILE
            q = np.array([[[xa, ya, 0], [xb, ya, 0], [xb, yb, 0]], [[xa, ya, 0], [xb, yb, 0], [xa, yb, 0]]], float)
            (out_a if (i + j) % 2 else out_b).append(q)
    return [(np.concatenate(out_a), TILE_A), (np.concatenate(out_b), TILE_B)]


def shadow_tris(pose):
    R, t = pose
    yaw = math.atan2(R[1, 0], R[0, 0])
    n = 28
    ang = np.linspace(0, 2 * math.pi, n + 1)
    ring = np.stack([48 * np.cos(ang), 62 * np.sin(ang)], 1)
    c, s = math.cos(yaw), math.sin(yaw)
    ring = ring @ np.array([[c, s], [-s, c]]) + t[:2]
    tr = [[[t[0], t[1], 0.4], [*ring[k], 0.4], [*ring[k + 1], 0.4]] for k in range(n)]
    tr = np.array(tr)
    return tr


# ============================================================================ overlays
def font(path, size):
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


F_BIG, F_MID, F_SUB, F_CHIP, F_SMALL = (font(FONT_B, 62), font(FONT_B, 34), font(FONT_R, 22), font(FONT_B, 26),
                                        font(FONT_R, 18))


def caption_at(t):
    cur = None
    for c in CAPTIONS:
        if t >= c[0]:
            cur = c
    return cur


def overlay(img, t, tk):
    im = img.convert("RGBA")
    lay = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(lay)
    d.rectangle([0, 0, W, 6], fill=ACCENT + (255,))
    d.text((W - 24, H - 22), "NAFSAN HUMANOID R1", font=F_SMALL, fill=(84, 110, 122, 230), anchor="rs")
    if t < T_INTRO or t > T_OUTRO:                                     # title cards
        a = int(255 * clamp(min((t - 0.2) / 0.6, (T_INTRO - 0.2 - t) / 0.4) if t < T_INTRO else (t - T_OUTRO) / 0.6, 0, 1))
        if a > 0:
            y0 = H - 250 if t < T_INTRO else 36                    # intro card at the bottom, outro card at the top
            d.rounded_rectangle([40, y0, 700, y0 + 152 + (44 if t < T_INTRO else 0)], 16, fill=(255, 255, 255, int(a * 0.85)))
            d.text((70, y0 + 16), "NAFSAN", font=F_SUB, fill=ACCENT + (a,))
            d.text((66, y0 + 38), "HUMANOID R1", font=F_BIG, fill=INK + (a,))
            sub = ("3D-printed Otto-style walking robot" if t < T_INTRO else
                   "micro:bit V2  ·  micro:Driver  ·  6 × SG90  ·  HC-SR04  ·  phone app")
            d.text((70, y0 + 114), sub, font=F_SUB if t < T_INTRO else F_SMALL, fill=(84, 110, 122, a))
            if t < T_INTRO:
                b = int(a * clamp((t - 0.9) / 0.4, 0, 1))
                d.text((70, y0 + 152), "8 printed parts  ·  2 beds of 200 × 200 mm  ·  no supports",
                       font=F_SMALL, fill=INK + (b,))
    else:
        c = caption_at(t)
        if c and c[2]:
            a = int(255 * clamp((t - c[0]) / 0.35, 0, 1))
            x = 40
            wid = (d.textlength(c[1], font=F_CHIP) + 46 if c[1] else 0) + d.textlength(c[2], font=F_MID)
            if c[3]:
                wid = max(wid, d.textlength(c[3], font=F_SUB))
            d.rounded_rectangle([26, 28, 54 + wid, 146 if c[3] else 104], 14, fill=(255, 255, 255, int(a * 0.8)))
            if c[1]:
                tw = d.textlength(c[1], font=F_CHIP)
                d.rounded_rectangle([x, 40, x + tw + 30, 92], 10, fill=ACCENT + (a,))
                d.text((x + 15, 66), c[1], font=F_CHIP, fill=(255, 255, 255, a), anchor="lm")
                x += tw + 46
            d.text((x, 66), c[2], font=F_MID, fill=INK + (a,), anchor="lm")
            if c[3]:
                d.text((40, 112), c[3], font=F_SUB, fill=(84, 110, 122, a))
        if tk["mode"] == "AVOID":
            dist = tk["dist"]
            txt = f"Eyes  {dist:.0f} cm" if dist < 400 else "Eyes  -- cm"
            d.rounded_rectangle([W - 250, 40, W - 40, 88], 10, fill=(38, 50, 56, 220))
            d.text((W - 145, 64), txt, font=F_CHIP, fill=(255, 255, 255, 255), anchor="mm")
        if tk["beep"]:
            d.text((W - 145, 112), "BEEP!", font=F_SUB, fill=ACCENT + (255,), anchor="mm")
    return Image.alpha_composite(im, lay).convert("RGB")


# ============================================================================ frames
_M = _TICKS = _WALL = _CENTRES = None


def _init(ticks, wall, centres):
    global _M, _TICKS, _WALL, _CENTRES
    _M, _TICKS, _WALL, _CENTRES = Model(), ticks, wall, centres


def render_frame(args):
    fi, path = args
    t = fi / FPS
    k = min(int(round(t * 1000 / TICK)), len(_TICKS) - 1)
    tk = _TICKS[k]
    az, el, sc = cam_at(t)
    centre, yaw = _CENTRES[k]
    az += yaw
    items = _M.robot(tk["j"], (tk["R"], tk["t"]), t=t)
    items += floor_tris(centre)
    items.append((shadow_tris((tk["R"], tk["t"])), (238, 244, 254)))
    if _WALL is not None and t >= 35.8:
        items.append((_WALL.tris(), (255, 183, 77)))
    img, _ = raster(items, az, el, sc * SS, centre, W * SS, H * SS)
    im = Image.fromarray(img).resize((W, H), Image.LANCZOS)
    overlay(im, t, tk).save(path)
    return fi


def main():
    test = "--test" in sys.argv
    print("Simulating the firmware + biped physics ...")
    ticks, wall = simulate()
    centres = camera_centres(ticks, wall)
    if any(tk["fallen"] for tk in ticks):
        print("  WARNING: the robot falls over in the simulation")
    hits = [k for k, tk in enumerate(ticks) if tk["mode"] == "AVOID" and tk["dist"] < AVOID_CM]
    if hits:
        print(f"  auto avoid: wall seen at {hits[0] * TICK / 1000:.1f} s")
    p = ticks[int(11.6 * 50)]["t"] - ticks[int(5.0 * 50)]["t"]
    print(f"  walk forward: {np.linalg.norm(p[:2]) / 6.6:.0f} mm/s")
    nf = int(T_END * FPS)
    if test:
        out = os.path.join(g.IMG_DIR, "anim_test")
        os.makedirs(out, exist_ok=True)
        sel = [int(s * FPS) for s in (0.5, 2.4, 3.6, 4.4, 7.0, 13.0, 17.0, 21.5, 24.0, 27.0, 31.0, 34.0, 38.0, 42.0, 49.5)]
        jobs = [(f, os.path.join(out, f"t_{f / FPS:05.1f}s.png")) for f in sel]
    else:
        shutil.rmtree(FRAMES, ignore_errors=True)
        os.makedirs(FRAMES)
        jobs = [(f, os.path.join(FRAMES, f"f_{f:05d}.png")) for f in range(nf)]
    print(f"Rendering {len(jobs)} frames ...")
    with mp.Pool(max(1, os.cpu_count() - 1), initializer=_init, initargs=(ticks, wall, centres)) as pool:
        for n, _ in enumerate(pool.imap_unordered(render_frame, jobs, chunksize=4)):
            if n % 60 == 0:
                print(f"  {n}/{len(jobs)}", flush=True)
    if test:
        return
    print("Encoding ...")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i", os.path.join(FRAMES, "f_%05d.png"),
                    "-c:v", "libx264", "-preset", "slow", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                    OUT_MP4], check=True)
    # short GIF preview (the walk) for the README
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", "6.0", "-t", "4.5", "-i", OUT_MP4, "-vf",
                    "fps=15,scale=560:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse",
                    OUT_GIF], check=True)
    shutil.rmtree(FRAMES, ignore_errors=True)
    print("wrote", OUT_MP4, f"({os.path.getsize(OUT_MP4) / 1e6:.1f} MB)")
    print("wrote", OUT_GIF, f"({os.path.getsize(OUT_GIF) / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
