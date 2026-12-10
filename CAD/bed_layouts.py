#!/usr/bin/env python3
"""NAFSAN HUMANOID R1 - combined print beds for a 200 x 200 mm printer bed.

  BED 1  body (floor down) + lid (top down) + tray        (the big parts)
  BED 2  2 legs + left foot + right foot + 2 arms          (the moving parts)

Every part is in its print orientation (no supports needed). Parts are at least GAP mm apart
(measured on the real shapes' bounding boxes) and the whole layout stays inside 190 x 190 mm
(5 mm margin). Also writes each single part to STL/single_parts/ for reprints.

Run: python bed_layouts.py   ->  ../STL/*.stl and ../Images/bed_*.png
"""
import os
import shutil

import humanoid_generator as g

BED, MARGIN, GAP = 200.0, 5.0, 8.0
OUT = os.path.join(g.ROOT, "STL")
SINGLE = os.path.join(OUT, "single_parts")


def on_bed(m):
    bb = m.bounding_box()
    return m.translate((-bb[0], -bb[1], -bb[2]))


def place(m, x0, y0):
    bb = m.bounding_box()
    return m.translate((x0 - bb[0], y0 - bb[1], -bb[2]))


def size(m):
    bb = m.bounding_box()
    return bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]


def check(name, parts):
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            (na, a), (nb, b) = parts[i], parts[j]
            a, b = a.bounding_box(), b.bounding_box()
            gap = max(b[0] - a[3], a[0] - b[3], b[1] - a[4], a[1] - b[4])
            assert gap >= GAP - 0.01, f"{name}: {na} and {nb} only {gap:.1f} mm apart"
    allb = g.union([p for _, p in parts]).bounding_box()
    w, d, h = allb[3] - allb[0], allb[4] - allb[1], allb[5] - allb[2]
    assert w <= BED - 2 * MARGIN and d <= BED - 2 * MARGIN, f"{name}: {w:.0f} x {d:.0f} mm is too big"
    assert abs(allb[2]) < 1e-6, f"{name}: not on the bed"
    print(f"  {name}: layout {w:.0f} x {d:.0f} x {h:.0f} mm, parts >= {GAP:.0f} mm apart  OK")
    return w, d, h


def centre(parts):
    bb = g.union([p for _, p in parts]).bounding_box()
    dx, dy = -(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2
    return [(n, p.translate((dx, dy, 0))) for n, p in parts]


def rows(items):
    """items: rows of (name, mesh). Packs each row left to right, rows bottom to top."""
    out, y = [], 0.0
    for row in items:
        x, h = 0.0, 0.0
        for name, m in row:
            w, d, _ = size(m)
            out.append((name, place(m, x, y)))
            x += w + GAP
            h = max(h, d)
        y += h + GAP
    return out


def render_bed(parts, colours, path):
    plate = g.box(-BED / 2, BED / 2, -BED / 2, BED / 2, -1.2, -0.2)
    g.render([(plate, (95, 130, 175))] + [(p, colours[n.split()[0]]) for n, p in parts], path,
             az=-35, el=50, W=1200, Hh=900)


def print_parts():
    """Every printed part in its print orientation, sitting on z = 0."""
    a = g.arm_part().rotate((-90, 0, 0))
    return {"body": on_bed(g.body()),
            "lid": on_bed(g.flip_z(g.lid())),
            "tray": on_bed(g.tray()),
            "leg": on_bed(g.flip_z(g.leg_part())),
            "footL": on_bed(g.foot_part("L")),
            "footR": on_bed(g.foot_part("R")),
            "arm": on_bed(a)}


def main():
    os.makedirs(SINGLE, exist_ok=True)
    P = print_parts()
    print("Single parts:")
    for k, n in (("body", "HUMANOID_body_x1.stl"), ("lid", "HUMANOID_lid_x1_top_down.stl"),
                 ("tray", "HUMANOID_tray_x1.stl"), ("leg", "HUMANOID_leg_x2.stl"),
                 ("footL", "HUMANOID_foot_LEFT_x1.stl"), ("footR", "HUMANOID_foot_RIGHT_x1.stl"),
                 ("arm", "HUMANOID_arm_x2.stl")):
        g.save_stl(P[k], n, SINGLE)

    tray_r = P["tray"].rotate((0, 0, 90))
    bed1 = rows([[("tray", tray_r)],
                 [("body", P["body"]), ("lid", P["lid"])]])
    arm_r = P["arm"]
    bed2 = rows([[("arm 1", arm_r), ("arm 2", arm_r), ("leg 1", P["leg"]), ("leg 2", P["leg"])],
                 [("foot L", P["footL"]), ("foot R", P["footR"])]])

    colours = {"body": g.ORANGE, "lid": g.ORANGE, "tray": g.DARK, "leg": g.ORANGE, "foot": g.DARK,
               "arm": g.ORANGE}
    print("Print beds:")
    for name, parts, stl, png in (("BED 1", bed1, "NAFSAN_HUMANOID_BED_1_body_lid_tray.stl", "bed_1_layout.png"),
                                  ("BED 2", bed2, "NAFSAN_HUMANOID_BED_2_legs_feet_arms.stl", "bed_2_layout.png")):
        parts = centre(parts)
        check(name, parts)
        g.save_stl(g.union([p for _, p in parts]), stl, OUT)
        render_bed(parts, colours, os.path.join(g.IMG_DIR, png))
    shutil.copy2(os.path.join(g.IMG_DIR, "humanoid_iso.png"), os.path.join(OUT, "preview_finished_robot.png"))
    for f in ("bed_1_layout.png", "bed_2_layout.png"):
        shutil.copy2(os.path.join(g.IMG_DIR, f), os.path.join(OUT, "preview_" + f))


if __name__ == "__main__":
    main()
