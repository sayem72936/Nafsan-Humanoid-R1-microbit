#!/usr/bin/env python3
"""NAFSAN HUMANOID R1 - 2D design sheet: front / side / rear / top views to scale with dimensions,
plus an inside view (lid, tray and board removed) and the underside, with every part numbered.

Run:  python design_sheet.py      (needs manifold3d, numpy, pillow and Google Chrome or Edge for PNG export)
Writes Images/humanoid_2D_design_sheet.svg and .png, plus each view as its own PNG (Images/2D/).
"""
import base64
import os
import subprocess

import numpy as np
from PIL import Image

import humanoid_generator as g

IMG = g.IMG_DIR
VIEWS = os.path.join(IMG, "2D")
S = 3.4            # pixels per mm in the 2D views
M = 20             # margin around each view (px)
SHEET_W, SHEET_H = 2800, 1500
BG = (255, 255, 255)
CHROME = [r"C:\Program Files\Google\Chrome\Application\chrome.exe",
          r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"]
PIN = [("hip L", "S1"), ("hip R", "S2"), ("ankle L", "S3"), ("ankle R", "S4"), ("arm L", "S5"), ("arm R", "S6")]


def inside_items():
    """Body + everything in it, without the lid, the tray and the board (to see the bottom layer)."""
    items = [(m, c) for m, c in g.assembly_items(lid_on=False)]
    drop = {id(m) for k, m in g.hw_static() if k in ("tray", "board")}
    return [(m, c) for m, c in items if id(m) not in drop]


def main():
    os.makedirs(VIEWS, exist_ok=True)
    print("Building assembly ...")
    full = g.assembly_items()
    inside = inside_items()
    bb = g.union([m for m, _ in full]).bounding_box()      # xmin ymin zmin xmax ymax zmax
    x0, y0, z0, x1, y1, z1 = bb
    GZ = g.Z_GROUND
    TOP = g.TUB_H + g.LID_T
    L, Wd = x1 - x0, y1 - y0
    H = TOP - GZ
    sb = g.body().bounding_box()
    print(f"Overall {L:.0f} x {Wd:.0f} x {H:.0f} mm")

    print("Rendering 2D views ...")
    views = {
        "front":  (full, dict(az=0, el=0)),
        "side":   (full, dict(az=-90, el=0)),         # right-hand side, front to the right
        "rear":   (full, dict(az=180, el=0)),
        "top":    (full, dict(az=-90, el=89.95)),     # front to the right, left side up
        "inside": (inside, dict(az=-90, el=89.95)),
        "under":  (full, dict(az=-90, el=-89.95)),
    }
    size, cam = {}, {}
    for name, (items, v) in views.items():
        size[name] = g.render(items, os.path.join(VIEWS, f"humanoid_2D_{name}.png"), bg=BG,
                              px_per_mm=S, margin=M, **v)[:2]
        cam[name] = dict(g.LAST_VIEW)
    iso_w, iso_h = 1060, 600
    g.render(full, os.path.join(VIEWS, "humanoid_2D_iso.png"), az=-40, el=16, W=iso_w, Hh=iso_h, bg=BG, fill=0.92)

    # ---------------------------------------------------------------- SVG sheet
    pos = {"front": (110, 150), "side": (720, 150), "rear": (1150, 150),
           "top": (110, 800), "inside": (560, 800), "under": (1010, 800)}
    ISO = (1700, 120)
    out = []
    e = out.append

    def t(x, y, s, size=16, anchor="middle", weight="normal", fill="#263238"):
        e(f'<text x="{x:.1f}" y="{y:.1f}" font-family="Segoe UI, Arial" font-size="{size}" '
          f'font-weight="{weight}" fill="{fill}" text-anchor="{anchor}" dominant-baseline="middle">{s}</text>')

    def dim_h(xa, xb, y, label, ext_from=None, w=92):
        if ext_from is not None:
            for x in (xa, xb):
                e(f'<line x1="{x:.1f}" y1="{ext_from:.1f}" x2="{x:.1f}" y2="{y + (6 if y > ext_from else -6):.1f}" '
                  f'stroke="#90a4ae" stroke-width="1" stroke-dasharray="4 3"/>')
        e(f'<line x1="{xa:.1f}" y1="{y:.1f}" x2="{xb:.1f}" y2="{y:.1f}" stroke="#e65100" stroke-width="1.8" '
          f'marker-start="url(#a)" marker-end="url(#a)"/>')
        e(f'<rect x="{(xa + xb) / 2 - w / 2:.1f}" y="{y - 12:.1f}" width="{w}" height="24" fill="#fff"/>')
        t((xa + xb) / 2, y, label, 17, weight="bold", fill="#e65100")

    def dim_v(ya, yb, x, label, ext_from=None, h=88):
        if ext_from is not None:
            for y in (ya, yb):
                e(f'<line x1="{ext_from:.1f}" y1="{y:.1f}" x2="{x + (6 if x > ext_from else -6):.1f}" y2="{y:.1f}" '
                  f'stroke="#90a4ae" stroke-width="1" stroke-dasharray="4 3"/>')
        e(f'<line x1="{x:.1f}" y1="{ya:.1f}" x2="{x:.1f}" y2="{yb:.1f}" stroke="#e65100" stroke-width="1.8" '
          f'marker-start="url(#a)" marker-end="url(#a)"/>')
        hh = min(h, abs(yb - ya) - 14)
        e(f'<rect x="{x - 14:.1f}" y="{(ya + yb) / 2 - hh / 2:.1f}" width="28" height="{hh:.1f}" fill="#fff"/>')
        e(f'<text x="{x:.1f}" y="{(ya + yb) / 2:.1f}" font-family="Segoe UI, Arial" font-size="17" font-weight="bold" '
          f'fill="#e65100" text-anchor="middle" dominant-baseline="middle" '
          f'transform="rotate(-90 {x:.1f} {(ya + yb) / 2:.1f})">{label}</text>')

    def P(view, x, y, z):
        """Robot point (mm) -> sheet pixel, exact for every view."""
        c = cam[view]
        p = np.array([x, y, z], float)
        px, py = pos[view]
        return (px + float(p @ c["r"]) * c["scale"] + c["off"][0],
                py + c["H"] - (float(p @ c["u"]) * c["scale"] + c["off"][1]))

    def centre_line(xa, ya, xb, yb):
        e(f'<line x1="{xa:.1f}" y1="{ya:.1f}" x2="{xb:.1f}" y2="{yb:.1f}" stroke="#1e88e5" stroke-width="1" '
          f'stroke-dasharray="10 4 2 4"/>')

    e(f'<svg xmlns="http://www.w3.org/2000/svg" width="{SHEET_W}" height="{SHEET_H}" viewBox="0 0 {SHEET_W} {SHEET_H}">')
    e('<defs><marker id="a" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="9" markerHeight="9" '
      'orient="auto-start-reverse"><path d="M0,1 L10,5 L0,9 z" fill="#e65100"/></marker></defs>')
    e(f'<rect width="{SHEET_W}" height="{SHEET_H}" fill="#fff"/>')
    e(f'<rect x="12" y="12" width="{SHEET_W - 24}" height="{SHEET_H - 24}" fill="none" stroke="#37474f" stroke-width="2"/>')
    t(40, 54, "NAFSAN HUMANOID R1 — 2D Design Sheet", 36, "start", "bold", "#e65100")
    t(40, 92, "Otto-style 2-legged Bluetooth walking robot · micro:bit V2 + micro:Driver · 6× SG90 · "
              f"HC-SR04 eyes   —   views drawn to scale (1 mm = {S} px), standing at the neutral pose, "
              "all dimensions in mm, numbers = parts list", 18, "start", "normal", "#546e7a")

    def b64(name):
        with open(os.path.join(VIEWS, f"humanoid_2D_{name}.png"), "rb") as f:
            return "data:image/png;base64," + base64.b64encode(f.read()).decode()

    for name, (px, py) in pos.items():
        w, h = size[name]
        e(f'<image href="{b64(name)}" x="{px}" y="{py}" width="{w}" height="{h}"/>')
    e(f'<image href="{b64("iso")}" x="{ISO[0]}" y="{ISO[1]}" width="{iso_w}" height="{iso_h}"/>')

    cap = {"front": "FRONT VIEW", "side": "RIGHT SIDE VIEW   (front ▶)", "rear": "REAR VIEW",
           "top": "TOP VIEW   (front ▶)", "inside": "INSIDE — LID, TRAY + BOARD REMOVED",
           "under": "UNDERSIDE   (front ▶)"}
    for name, (px, py) in pos.items():
        w, h = size[name]
        t(px + w / 2, py + h + 48, cap[name], 19, weight="bold")
    t(ISO[0] + iso_w / 2, ISO[1] + iso_h + 6, "3D VIEW", 19, weight="bold")

    # ---- FRONT view dimensions
    fa, ft = P("front", 0, y0, TOP)
    fb, fg = P("front", 0, y1, GZ)
    dim_h(fa, fb, fg + 30, f"{Wd:.0f}", ext_from=fg - 10)
    dim_v(ft, fg, fa - 34, f"{H:.0f}", ext_from=fa + 80)
    e(f'<line x1="{fa - 10:.1f}" y1="{fg:.1f}" x2="{fb + 10:.1f}" y2="{fg:.1f}" stroke="#78909c" stroke-width="1.5"/>')
    sa, _ = P("front", 0, sb[1], 0)
    sbb, _ = P("front", 0, sb[4], 0)
    dim_h(sa, sbb, ft - 26, f"body {sb[4] - sb[1]:.0f}", ext_from=ft + 30, w=96)
    la, _ = P("front", 0, -g.HIP_Y, 0)
    lb, _ = P("front", 0, g.HIP_Y, 0)
    _, zh = P("front", 0, 0, g.Z_HORN)
    for xx in (la, lb):
        centre_line(xx, zh - 70, xx, fg + 8)
    _, zf = P("front", 0, 0, 0)
    dim_h(la, lb, fg - 128, f"legs {2 * g.HIP_Y:.0f}", w=92)

    # ---- SIDE view dimensions
    sx0, sz1 = P("side", x0, 0, TOP)
    sx1, sz0 = P("side", x1, 0, GZ)
    e(f'<line x1="{sx0 - 10:.1f}" y1="{sz0:.1f}" x2="{sx1 + 10:.1f}" y2="{sz0:.1f}" stroke="#78909c" stroke-width="1.5"/>')
    t(sx1 + 6, sz0 + 14, "ground", 13, "end", fill="#78909c")
    dim_h(sx0, sx1, sz0 + 30, f"{L:.0f}")
    _, pz = P("side", 0, 0, 0)                                        # floor underside
    dim_v(pz, sz0, sx1 + 30, f"{-GZ:.0f}", ext_from=sx1 - 60, h=40)
    t(sx1 + 50, (pz + sz0) / 2 - 8, "floor", 13, "start", fill="#78909c")
    t(sx1 + 50, (pz + sz0) / 2 + 9, "height", 13, "start", fill="#78909c")
    _, za = P("side", 0, 0, g.Z_ANK_W)
    dim_v(za, sz0, sx0 - 30, f"{g.Z_ANK_W - GZ:.0f}", ext_from=sx0 + 70, h=40)
    t(sx0 - 54, (za + sz0) / 2, "ankle", 13, "end", fill="#78909c")
    _, zs = P("side", 0, 0, g.Z_SH)
    centre_line(sx0 - 6, zs, sx1 + 6, zs)
    t(sx1 + 12, zs, "shoulders", 13, "start", fill="#1e88e5")

    # ---- TOP view dimensions
    ax, ay = P("top", x0, y1, TOP)
    bx, by = P("top", x1, y0, TOP)
    dim_h(ax, bx, ay - 26, f"{L:.0f}", ext_from=ay + 10)
    dim_v(ay, by, ax - 34, f"{Wd:.0f}", ext_from=ax + 10)

    # ---- numbered balloons (parts list below)
    def balloon(n, view, pt, dx, dy):
        tx, ty = P(view, *pt)
        bxx, byy = tx + dx, ty + dy
        e(f'<line x1="{tx:.1f}" y1="{ty:.1f}" x2="{bxx:.1f}" y2="{byy:.1f}" stroke="#fff" stroke-width="5"/>')
        e(f'<line x1="{tx:.1f}" y1="{ty:.1f}" x2="{bxx:.1f}" y2="{byy:.1f}" stroke="#37474f" stroke-width="1.8"/>')
        e(f'<circle cx="{tx:.1f}" cy="{ty:.1f}" r="4.5" fill="#37474f" stroke="#fff" stroke-width="1.5"/>')
        e(f'<circle cx="{bxx:.1f}" cy="{byy:.1f}" r="16" fill="#fff" stroke="#e65100" stroke-width="2.6"/>')
        t(bxx, byy + 1, str(n), 17, weight="bold", fill="#e65100")

    def leg(side, p):
        return tuple(g.pt(g.T_leg(side), p))

    def foot(side, p):
        return tuple(g.pt(g.foot_frame(side), p))

    def arm(side, p):
        return tuple(g.pt(g.T_arm(side), p))

    Bc = g.BATT_X
    PARTS = [
        (1, "Body (printed, orange)", [("front", (g.BX1, 30, 20), -70, 40), ("side", (g.BX0, -g.BY, 30), -60, 40)]),
        (2, "Lid (printed)", [("rear", (g.BX0, 20, TOP - 1.5), 50, -50)]),
        (3, "Rocker power switch (lid)", [("top", (g.SWITCH[0], g.SWITCH[1], TOP + 2), -60, -40)]),
        (4, "HC-SR04 ultrasonic eyes", [("front", (g.BX1 + 10, g.SR04_EYE_DY, g.Z_EYE), 90, -70),
                                        ("inside", (g.SR04_X - 2, -12, g.Z_EYE), 40, 60)]),
        (5, "Arm servo SG90 ×2 (in the side walls)", [("inside", (g.ARM_X + 4, g.BY - 10, g.Z_SH + 6), 60, -60),
                                                      ("rear", (g.ARM_X, -g.BY - 6, g.Z_SH), -50, -70)]),
        (6, "Arm (printed) ×2", [("front", arm("L", (0, 0, -g.ARM_L)), 50, 30),
                                 ("side", arm("R", (0, g.ARM_T, -30)), 50, 30)]),
        (7, "2 × 18650 battery holder", [("inside", ((Bc[0] + Bc[1]) / 2, 20, g.BATT[1]), -60, -60)]),
        (8, "5 V 3 A buck converter", [("inside", (3, 0, g.FLOOR_T + 6), 40, 70)]),
        (9, "micro:bit V2 (forehead screen, USB on top)", [("front", (g.BX1, 18, (g.WIN_Z[0] + g.WIN_Z[1]) / 2), 90, -40)]),
        (10, "DFRobot micro:Driver DFR0548 (on the tray)", [("rear", (g.BOARD_CX, 0, g.Z_BRD + 20), 0, 0)]),
        (11, "Hip servo SG90 ×2 (under the floor)", [("front", (0, -g.HIP_Y, -5), -110, 10),
                                                     ("under", (5, g.HIP_Y, -6), 70, -60)]),
        (12, "Leg (printed) ×2", [("side", leg("R", (0, 0, g.PLATE_BOT - 2)), -70, -30),
                                  ("front", leg("R", (0, -g.LEG_W, -12)), -100, 20)]),
        (13, "Ankle servo SG90 ×2 (in the legs)", [("side", leg("R", (g.X_S0 + 8, -g.LEG_W, g.Z_ANK)), -70, 40),
                                                   ("rear", leg("L", (g.X_S0, 0, g.Z_ANK)), 70, 40)]),
        (14, "Foot (printed) left + right", [("front", foot("L", (0, 14, -g.SOLE_D - 1)), 70, 50),
                                              ("under", foot("R", (-15, -10, -g.SOLE_D - g.SOLE_T)), -40, 60)]),
        (15, "Engraved NAFSAN / HUMANOID R1 (lid)", [("top", (0, -10, TOP), 70, 60)]),
        (16, "M3 × 10 lid screws ×4", [("top", (g.POSTS[2][0], g.POSTS[2][1], TOP), 60, -50)]),
        (17, "Velcro strap slots (battery)", [("under", ((Bc[0] + Bc[1]) / 2, g.IY - 1.9, 0), -60, -50)]),
    ]
    PARTS[9] = (10, PARTS[9][1], [])          # the board is hidden in every view: listed only
    for n, _name, spots in PARTS:
        for view, pt, dx, dy in spots:
            balloon(n, view, pt, dx, dy)

    # ---- parts list (bottom right of the views)
    lx, ly = 1500, 830
    e(f'<rect x="{lx}" y="{ly - 30}" width="560" height="{38 + 9 * 26}" rx="8" fill="#f5f7f9" '
      f'stroke="#cfd8dc" stroke-width="1.5"/>')
    t(lx + 18, ly - 10, "PARTS LIST", 16, "start", "bold", "#37474f")
    for i, (n, name, _s) in enumerate(PARTS[:9]):
        ccx, cyy = lx + 28, ly + 20 + i * 26
        e(f'<circle cx="{ccx:.1f}" cy="{cyy:.1f}" r="10" fill="#fff" stroke="#e65100" stroke-width="1.8"/>')
        t(ccx, cyy + 1, str(n), 12, weight="bold", fill="#e65100")
        t(ccx + 18, cyy, name, 15, "start", "normal", "#37474f")
    if len(PARTS) > 9:
        e(f'<rect x="{lx + 572}" y="{ly - 30}" width="560" height="{38 + 9 * 26}" rx="8" fill="#f5f7f9" '
          f'stroke="#cfd8dc" stroke-width="1.5"/>')
        for i, (n, name, _s) in enumerate(PARTS[9:]):
            ccx, cyy = lx + 600, ly + 20 + i * 26
            e(f'<circle cx="{ccx:.1f}" cy="{cyy:.1f}" r="10" fill="#fff" stroke="#e65100" stroke-width="1.8"/>')
            t(ccx, cyy + 1, str(n), 12, weight="bold", fill="#e65100")
            t(ccx + 18, cyy, name, 15, "start", "normal", "#37474f")

    # ---- notes / title block (under the 3D view)
    com, mass = g.centre_of_mass()
    nx, ny = 1500, 1130
    rows = [("Overall size", f"{L:.0f} × {Wd:.0f} × {H:.0f} mm standing (L × W × H)"),
            ("Body", f"{sb[3] - sb[0]:.0f} × {sb[4] - sb[1]:.0f} × {g.TUB_H:.0f} mm tub + {g.LID_T:.0f} mm lid"),
            ("Legs", f"{2 * g.HIP_Y:.0f} mm apart, ankle axis {g.Z_ANK_W - GZ:.0f} mm up"),
            ("Feet", f"{g.SOLE_X[1] - g.SOLE_X[0]:.0f} × {g.SOLE_Y[1] - g.SOLE_Y[0]:.0f} mm soles"),
            ("Arms", f"{g.ARM_L:.0f} mm long, shoulders {g.Z_SH - GZ:.0f} mm up"),
            ("Weight", f"about {mass:.0f} g with batteries, centre of mass {com[2] - GZ:.0f} mm up")]
    e(f'<rect x="{nx}" y="{ny - 14}" width="1132" height="116" rx="8" fill="#fff8f2" '
      f'stroke="#ffcc80" stroke-width="1.5"/>')
    for i, (k, v) in enumerate(rows):
        col = 0 if i < 3 else 1
        rx = nx + 20 + col * 572
        ry = ny + 10 + (i % 3) * 31
        t(rx, ry, k, 15, "start", "bold", "#5d4037")
        t(rx + 120, ry, v, 15, "start", "normal", "#37474f")

    # ---- servo map + notes
    bx0, by0 = 1500, 1290
    e(f'<rect x="{bx0}" y="{by0 - 24}" width="1132" height="196" rx="8" fill="#fff8f2" stroke="#ffcc80" stroke-width="1.5"/>')
    t(bx0 + 18, by0 - 4, "SERVO MAP  ·  NOTES", 16, "start", "bold", "#e65100")
    pins = "   ·   ".join(f"{k} {p}" for k, p in PIN)
    notes = [f"Servo plugs on the micro:Driver G-VIN-S headers:  {pins}",
             "L / R = the robot's own left / right (its left is on YOUR right when it faces you).",
             "Both legs and both arms are identical parts. The feet come as a left and a right (mirror images).",
             "NAFSAN / HUMANOID R1 engraved 0.8 mm into the lid - fill with white paint or a paint marker.",
             "Joint limits in the firmware: hips and ankles ±30°, arms 5° … 175° (checked by check_fit.py)."]
    for i, s in enumerate(notes):
        t(bx0 + 22, by0 + 26 + i * 31, "•  " + s, 15.5, "start", "normal", "#37474f")
    e("</svg>")

    svg_path = os.path.join(IMG, "humanoid_2D_design_sheet.svg")
    with open(svg_path, "w", encoding="utf-8") as f:
        f.write("\n".join(out))
    print("  wrote", os.path.basename(svg_path))

    # ---------------------------------------------------------------- PNG via headless browser
    exe = next((c for c in CHROME if os.path.exists(c)), None)
    if not exe:
        print("  (no Chrome/Edge found - open the SVG in a browser instead)")
        return
    html = os.path.join(IMG, "_sheet.html")
    with open(html, "w", encoding="utf-8") as f:
        f.write(f"<html><body style='margin:0'><img src='humanoid_2D_design_sheet.svg' "
                f"width='{SHEET_W}' height='{SHEET_H}'></body></html>")
    tmp = os.path.join(IMG, "_sheet_full.png")
    subprocess.run([exe, "--headless=new", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=1",
                    "--allow-file-access-from-files", f"--window-size={SHEET_W + 40},{SHEET_H + 200}",
                    f"--screenshot={tmp}", "file:///" + html.replace("\\", "/")],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120)
    Image.open(tmp).convert("RGB").crop((0, 0, SHEET_W, SHEET_H)).save(
        os.path.join(IMG, "humanoid_2D_design_sheet.png"), optimize=True)
    os.remove(tmp)
    os.remove(html)
    print("  wrote humanoid_2D_design_sheet.png")


if __name__ == "__main__":
    main()
