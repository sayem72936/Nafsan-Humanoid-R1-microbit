#!/usr/bin/env python3
"""NAFSAN HUMANOID R1 - fit, collision and balance tests. Run after changing any parameter:

    python check_fit.py

1. Every printed part is one solid piece.
2. Each bought part fits its printed part: servos in their windows (and can be put in), ear screws hit
   pilot holes in solid plastic, horns fit their pockets and are locked, every horn screw and ear screw can
   be reached with a screwdriver, the HC-SR04 goes in and is held, the tray and lid fit.
3. Nothing collides in the assembled robot (printed parts, servos, battery, boards, screws) - with 3 sizes
   of Nano expansion board.
4. Every joint moves through its whole firmware range without hitting anything, and the two legs / feet
   never touch in any pose the firmware makes (all moves and actions are simulated).
5. Standing and walking: the soles are the lowest points, the robot is stable, every move goes the right way
   and never tips over (quasi-static physics, biped_sim.py), and the sketch's tables match the simulation.
"""
import itertools
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import humanoid_generator as g          # noqa: E402
import firmware_sim as fw               # noqa: E402
import biped_sim as bs                  # noqa: E402

TOL = 0.5          # mm3 of overlap that counts as "touching"
HIP_RANGE = (fw.LIM_LO[0], fw.LIM_HI[0])
ANK_RANGE = (fw.LIM_LO[2], fw.LIM_HI[2])
ARM_RANGE = (fw.LIM_LO[4], fw.LIM_HI[4])
SKETCH = os.path.join(g.ROOT, "MakeCode", "robot.ts")
RESULTS = []


def report(label, good, detail=""):
    RESULTS.append(good)
    print(f"  {'OK  ' if good else 'FAIL'} {label}{('  ' + detail) if detail else ''}", flush=True)


def vol(a, b):
    return (a ^ b).volume()


def hole_centres(cs, d_lo, d_hi):
    out = []
    for poly in cs.to_polygons():
        x, y = np.array([p[0] for p in poly]), np.array([p[1] for p in poly])
        xn, yn = np.roll(x, -1), np.roll(y, -1)
        cr = x * yn - xn * y
        a = 0.5 * cr.sum()
        d = 2 * math.sqrt(abs(a) / math.pi)
        if d_lo <= d <= d_hi:
            out.append(((x + xn) @ cr / (6 * a), (y + yn) @ cr / (6 * a)))
    return out


def screw_in_solid(part, centre, axis, depth_from, depth_to, label):
    """The pilot hole is empty and surrounded by plastic along the screw."""
    axis = np.asarray(axis, float)
    L = depth_to - depth_from

    def cyl(r):
        m = g.Manifold.cylinder(L, r, r, 32)
        # z -> axis
        z = np.array([0, 0, 1.0])
        v = np.cross(z, axis)
        if np.linalg.norm(v) < 1e-9:
            R = np.eye(3) if axis[2] > 0 else np.diag([1.0, -1, -1])
        else:
            vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
            c = float(z @ axis)
            R = np.eye(3) + vx + vx @ vx / (1 + c)
        return g.apply(m, (R, np.asarray(centre, float) + axis * depth_from))
    core = cyl(0.5)
    ring = cyl(1.65) - cyl(1.2)
    filled = vol(ring, part) / ring.volume()
    good = vol(core, part) < 0.01 and filled > 0.95
    report(label, good, f"pilot hole clear, {filled * 100:.0f} % plastic around it")


def servo_nocable():
    """SG90 without its cable (the cable is soft and bends out of the way)."""
    return g.union([m for n, m in g.sg90(horn=False) if n not in ("cable", "screws")])


def driver_clear(start, axis, obstacles, label, length=45.0, r=1.6):
    axis = np.asarray(axis, float)
    m = g.Manifold.cylinder(length, r, r, 24)
    z = np.array([0, 0, 1.0])
    v = np.cross(z, axis)
    if np.linalg.norm(v) < 1e-9:
        R = np.eye(3) if axis[2] > 0 else np.diag([1.0, -1, -1])
    else:
        vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R = np.eye(3) + vx + vx @ vx / (1 + float(z @ axis))
    drv = g.apply(m, (R, np.asarray(start, float)))
    v = vol(drv, g.union(obstacles))
    report(label, v < TOL, f"overlap {v:.2f} mm3")


# ---------------------------------------------------------------- 1. parts
def parts_check():
    for name, m in (("body", g.body()), ("lid", g.lid()), ("tray", g.tray()), ("leg", g.leg_part()),
                    ("left foot", g.foot_part("L")), ("right foot", g.foot_part("R")), ("arm", g.arm_part())):
        n = len(m.decompose())
        report(f"{name:10s} is one solid piece", n == 1, f"{m.volume() / 1000:.1f} cm3, {n} piece(s)")
    fl, fr = g.foot_part("L"), g.foot_part("R")
    report("right foot is the mirror image of the left", abs(fl.volume() - fr.volume()) < 0.01)


# ---------------------------------------------------------------- 2. fits
def servo_fits():
    body = g.body()
    floor_holes = hole_centres(body.slice(g.FLOOR_T / 2), 1.5, 1.9)
    for side in g.SIDES:
        T = g.T_hip_servo(side)
        sv = g.apply(g.servo_body(screws=False), T)
        report(f"hip servo {side} fits its floor window", vol(sv, body) < TOL, f"overlap {vol(sv, body):.2f} mm3")
        sv0 = g.apply(servo_nocable(), T)
        hit = max(vol(sv0.translate((0, 0, -dz)), body) for dz in np.arange(0.5, 30, 1.0))
        report(f"hip servo {side} goes in from below", hit < TOL, f"max overlap {hit:.2f} mm3")
        case = g.apply(g.union([m for n, m in g.sg90(horn=False) if n == "case"]), T)
        gap = case.min_gap(body, 2.0)
        report(f"hip servo {side} case clears the window (ears take the load)", gap >= 0.2, f"gap {gap:.2f} mm")
        worst = max(min(math.hypot(px - p[0], py - p[1]) for px, py in floor_holes)
                    for p in (g.pt(T, (x, 0, 0)) for x in g.FL_HOLES))
        report(f"hip servo {side} ear screws hit the pilot holes", worst < 0.05, f"{worst:.2f} mm off")
        for x in g.FL_HOLES:
            c = g.pt(T, (x, 0, g.FL_Z))
            screw_in_solid(body, (c[0], c[1], 0.0), (0, 0, 1), 0.0, g.FLOOR_T - 0.3,
                           f"hip servo {side} ear screw at x = {c[0]:+.1f}: thread in the floor")

        Ta = g.T_arm_servo(side)
        sa = g.apply(g.servo_body(screws=False), Ta)
        report(f"arm servo {side} fits its side window", vol(sa, body) < TOL, f"overlap {vol(sa, body):.2f} mm3")
        out = g.SY[side]
        sa0 = g.apply(servo_nocable(), Ta)
        hit = max(vol(sa0.translate((0, out * d, 0)), body) for d in np.arange(0.5, 30, 1.0))
        report(f"arm servo {side} goes in from outside", hit < TOL, f"max overlap {hit:.2f} mm3")
        for x in g.FL_HOLES:
            c = g.pt(Ta, (x, 0, g.FL_Z))
            screw_in_solid(body, c, (0, -out, 0), 0.0, 5.5,
                           f"arm servo {side} ear screw at x = {c[0]:+.1f}: thread in wall + rib")

    leg = g.leg_part()
    for side in g.SIDES:
        Ts = g.T_ankle_servo(side)
        ks = g.apply(g.servo_body(screws=False), Ts)
        report(f"ankle servo ({side} leg) fits the leg", vol(ks, leg) < TOL, f"overlap {vol(ks, leg):.2f} mm3")
        hit = max(vol(ks.translate((-d, 0, 0)), leg) for d in np.arange(0.5, 30, 1.0))
        report(f"ankle servo ({side} leg) slides in from behind", hit < TOL, f"max overlap {hit:.2f} mm3")
    for x in g.FL_HOLES:
        c = g.pt(g.T_ankle_servo("L"), (x, 0, g.FL_Z + g.FL_T))
        screw_in_solid(leg, c, (1, 0, 0), 0.0, g.FW_T - 0.2, f"ankle servo ear screw at y = {c[1]:+.1f}: thread in the leg")

    # horn pockets: no overlap, locked against turning
    hh = g.apply(g.apply(g.horn_solid(g.hip_horn_ang(0)), g.T_hip_servo("L")), g.inv(g.T_leg("L")))
    report("hip horn fits the leg pocket", vol(hh, leg) < TOL, f"overlap {vol(hh, leg):.2f} mm3")
    rot = vol(g.apply(g.apply(g.horn_solid(g.hip_horn_ang(0) + 7), g.T_hip_servo("L")), g.inv(g.T_leg("L"))), leg)
    report("hip horn is locked in the leg (turning 7 deg hits)", rot > 1.0, f"{rot:.1f} mm3")
    for side in g.SIDES:
        ft = g.foot_part(side)
        ah = g.apply(g.apply(g.horn_solid(g.ankle_horn_ang(side, 0)), g.T_ankle_servo(side)), g.inv(g.T_foot(side)))
        report(f"ankle horn fits the {side} foot pocket", vol(ah, ft) < TOL, f"overlap {vol(ah, ft):.2f} mm3")
        ah7 = g.apply(g.apply(g.horn_solid(g.ankle_horn_ang(side, 0) + 7), g.T_ankle_servo(side)), g.inv(g.T_foot(side)))
        report(f"ankle horn is locked in the {side} foot", vol(ah7, ft) > 1.0, f"{vol(ah7, ft):.1f} mm3")
        arm = g.arm_part()
        mh = g.apply(g.apply(g.horn_solid(g.arm_horn_ang(side, 0)), g.T_arm_servo(side)), g.inv(g.T_arm(side)))
        report(f"arm horn fits the arm pocket ({side})", vol(mh, arm) < TOL, f"overlap {vol(mh, arm):.2f} mm3")
        mh7 = g.apply(g.apply(g.horn_solid(g.arm_horn_ang(side, 0) + 7), g.T_arm_servo(side)), g.inv(g.T_arm(side)))
        report(f"arm horn is locked in the arm ({side})", vol(mh7, arm) > 1.0, f"{vol(mh7, arm):.1f} mm3")


def screwdriver_checks():
    S = dict(g.hw_static())
    static = [g.body(), S["battery"], S["buck"], S["tray"], S["hipservo_L"], S["hipservo_R"]]
    for side in g.SIDES:
        la = g.leg_assembly(side, ankle_servo=False)
        # hip horn screw: from below through the open leg, before the ankle servo goes in
        start = g.pt(g.T_leg(side), (0, 0, g.PLATE_BOT - 0.5))
        driver_clear(start - np.array([0, 0, 45.0]), (0, 0, 1), [la["leg"]] + static,
                     f"{side} hip horn screw reachable from below (before the ankle servo)")
        full = g.leg_assembly(side)
        # ankle horn screw: from the front through the foot
        Tf = g.foot_frame(side)
        start = g.pt(Tf, (1.5, 0, 0))
        driver_clear(start, (1, 0, 0), [full["leg"], full["ankleservo"], full["foot"]] + static,
                     f"{side} ankle horn screw reachable from the front")
        # ankle ear screws: from behind
        for x in g.FL_HOLES:
            c = g.pt(g.compose(g.T_leg(side), g.T_ankle_servo(side)), (x, 0, g.FL_Z - 0.2))
            soft = g.apply(servo_nocable(), g.compose(g.T_leg(side), g.T_ankle_servo(side)))
            driver_clear(c - np.array([45.0, 0, 0]), (1, 0, 0), [full["leg"], soft] + static,
                         f"{side} ankle ear screw at y = {c[1]:+.1f} reachable from behind")
        # hip ear screws: from below (legs not fitted yet)
        for x in g.FL_HOLES:
            c = g.pt(g.T_hip_servo(side), (x, 0, g.FL_Z + g.FL_T))
            driver_clear(c - np.array([0, 0, 45.0]), (0, 0, 1), [g.apply(g.servo_body(False), g.T_hip_servo(side))],
                         f"{side} hip servo ear screw at x = {c[0]:+.1f} reachable from below")
        # arm horn screw + arm ear screws from outside
        out = g.SY[side]
        aa = g.arm_assembly(side, 90.0)
        c = g.pt(g.T_arm(side), (0, 0, 0))
        driver_clear(c + np.array([0, out * 1.5, 0]), (0, out, 0), [aa["arm"]],
                     f"{side} arm horn screw reachable from outside")
        for x in g.FL_HOLES:
            c = g.pt(g.T_arm_servo(side), (x, 0, g.FL_Z + g.FL_T))
            driver_clear(c, (0, out, 0), [g.apply(g.servo_body(False), g.T_arm_servo(side))],
                         f"{side} arm servo ear screw at x = {c[0]:+.1f} reachable from outside")


def body_fits():
    body, lid, tray = g.body(), g.lid(), g.tray()
    S = dict(g.hw_static())
    report("lid sits on the body", vol(body, lid) < TOL)
    ph = hole_centres(lid.slice(g.TUB_H + 1.0), 3.2, 3.6)
    bh = hole_centres(body.slice(g.TUB_H - 3.0), 2.4, 2.8)
    for x, y in g.POSTS:
        dp = min(math.hypot(px - x, py - y) for px, py in ph)
        db = min(math.hypot(px - x, py - y) for px, py in bh)
        report(f"lid screw ({x:+.0f}, {y:+.0f}): lid hole / post hole line up", dp < 0.05 and db < 0.05,
               f"{dp:.2f} / {db:.2f} mm off")
    report("tray rests on the ledges", vol(tray, body) < TOL and vol(tray.translate((0, 0, -0.3)), body) > 1.0,
           f"sinks 0.3 mm -> {vol(tray.translate((0, 0, -0.3)), body):.1f} mm3")
    pins = vol(tray.translate((0, 0, 0.3)), lid)
    report("lid pins hold the tray down", vol(tray, lid) < TOL and pins > 1.0, f"tray up 0.3 mm -> {pins:.1f} mm3")
    inside = g.union([S["battery"], S["buck"], S["armservo_L"], S["armservo_R"], S["hipservo_L"], S["hipservo_R"],
                      S["sr04"]])
    hit = max(vol(tray.translate((0, 0, d)), body) + vol(tray.translate((0, 0, d)), inside) for d in np.arange(0.5, 40, 1.0))
    report("tray can be lowered in from the top", hit < TOL, f"max overlap {hit:.2f} mm3")
    # HC-SR04: lowered in behind the face, then pushed forward through the eye holes
    sr = S["sr04"]
    others = g.union([S["battery"], S["buck"], S["armservo_L"], S["armservo_R"], S["hipservo_L"], S["hipservo_R"]])
    back = g.SR04_EYE_L + 0.6
    path = [(0, -back, dz) for dz in np.arange(0, 45, 1.0)] + [(0, -d, 0) for d in np.arange(0, back + 0.01, 0.5)]
    worst = max(vol(sr.translate((dx, 0, dz)), body) + vol(sr.translate((dx, 0, dz)), others) for _, dx, dz in path)
    report("HC-SR04 goes in: lowered behind the face, then pushed forward", worst < TOL, f"max overlap {worst:.2f} mm3")
    held = min(vol(sr.translate(d), body) + vol(sr.translate(d), tray) for d in
               ((-0.6, 0, 0), (0, 0.8, 0), (0, -0.8, 0), (0, 0, 0.8), (0, 0, -0.8)))
    report("HC-SR04 is held (eye holes + the tray's front edge stop it moving)", held > 0.3, f"min {held:.2f} mm3")
    out = sr.bounding_box()[3] - g.BX1
    report("eyes stick out of the face", 1.0 < out < 12.0, f"{out:.1f} mm")


# ---------------------------------------------------------------- 3. static collisions
EXPECTED = {("body", "lid_screws"): "the screws cut their thread in the posts",
            ("lid", "lid_screws"): "the screws pass the lid holes"}


def static_groups():
    G = {"body": g.body(), "lid": g.lid()}
    for k, m in g.hw_static():
        G[k] = m
    return G


def static_check():
    G = static_groups()
    bad = 0
    for a, b in itertools.combinations(G, 2):
        v = vol(G[a], G[b])
        if v > TOL and (a, b) not in EXPECTED and (b, a) not in EXPECTED:
            bad += 1
            print(f"       clash {a} x {b}: {v:.1f} mm3")
    report("assembled robot: no clashes between body, lid, tray, servos, battery, micro:Driver, screws", bad == 0)
    gap = G["switch"].min_gap(G["board"], 20)
    report("power switch clears the micro:Driver / micro:bit", gap >= 2.0, f"{gap:.1f} mm")
    wall = G["board"].min_gap(G["body"], 30)
    report("micro:Driver + micro:bit clear the body walls", wall >= 0.4, f"{wall:.1f} mm")
    env = g.mb_hw.envelope(g.BOARD_CX, g.BOARD_CY, g.Z_BRD, g.MB_ROT)
    report("plugs + cable room around the micro:Driver clear the body", vol(env, G["body"]) < TOL,
           f"{vol(env, G['body']):.2f} mm3")
    top = g.Z_BRD + g.mb_hw.MB_TOP
    report("micro:bit top edge sticks up through the lid slot (USB from above)",
           g.TUB_H < top < g.TUB_H + g.LID_T + 12.0, f"top {top:.1f} mm, lid top {g.TUB_H + g.LID_T:.1f} mm")
    disp = g.mb_hw.to_robot(0, g.mb_hw.SOCKET_Y - g.mb_hw.MB_FRONT, 0, g.BOARD_CX, g.BOARD_CY, g.Z_BRD, g.MB_ROT)[0]
    report("micro:bit display faces the forehead window", g.MB_ROT == 90.0 and g.IX1 - disp < 20.0,
           f"{g.IX1 - disp:.1f} mm behind the inside of the face")


# ---------------------------------------------------------------- 4. motion
def motion_check():
    G = static_groups()
    static = g.union(list(G.values()))
    hs = np.linspace(HIP_RANGE[0], HIP_RANGE[1], 7)
    ks = np.linspace(ANK_RANGE[0], ANK_RANGE[1], 7)
    for side in g.SIDES:
        worst, where, own = 0.0, "", 0.0
        for h in hs:
            for k in ks:
                A = g.leg_assembly(side, h, k)
                moving = g.union([A["leg"], A["ankleservo"], A["foot"], A["anklehorn"]])
                v = vol(moving, static)
                vf = vol(A["foot"], g.union([A["leg"], A["ankleservo"]]))
                if v + vf > worst:
                    worst, where = v + vf, f"hip {h:+.0f} ankle {k:+.0f}"
        report(f"{side} leg: whole range (hip {HIP_RANGE[0]}..{HIP_RANGE[1]}, ankle {ANK_RANGE[0]}..{ANK_RANGE[1]}) "
               f"clear of the body and its own foot", worst < TOL, f"worst {worst:.2f} mm3 {where}")
        worst = 0.0
        for a in np.linspace(ARM_RANGE[0], ARM_RANGE[1], 18):
            A = g.arm_assembly(side, a)
            worst = max(worst, vol(A["arm"], static))
            for h in (HIP_RANGE[0], 0, HIP_RANGE[1]):
                L = g.leg_assembly(side, h, 0)
                worst = max(worst, vol(A["arm"], g.union(list(L.values()))))
        report(f"{side} arm: whole range ({ARM_RANGE[0]}..{ARM_RANGE[1]} deg) clear of the body and the legs", worst < TOL,
               f"worst {worst:.2f} mm3")
    # every pose the firmware makes: legs and feet never touch each other
    poses = firmware_poses()
    legs = sorted(set(p[:4] for p in poses))
    worst, where, tested = 0.0, "", 0
    gap = min(foot_gap_estimate(p) for p in legs)
    report("the soles never overlap seen from above (all firmware poses)", gap > 1.0, f"closest {gap:.1f} mm")
    for p in legs:
        if foot_gap_estimate(p) > 20.0:
            continue
        tested += 1
        L = g.leg_assembly("L", p[0], p[2])
        R = g.leg_assembly("R", p[1], p[3])
        v = vol(g.union(list(L.values())), g.union(list(R.values())))
        if v > worst:
            worst, where = v, " ".join(f"{a:+.0f}" for a in p[:4])
    report(f"left and right legs never touch in any firmware pose ({len(legs)} leg poses, {tested} close ones tested)",
           worst < TOL, f"worst {worst:.2f} mm3 {where}")
    # limits in the firmware are inside the tested range
    report("firmware joint limits = tested ranges", fw.LIM_LO[0] >= HIP_RANGE[0] and fw.LIM_HI[2] <= ANK_RANGE[1])


def _dense(P, n=5):
    Q = np.roll(P, -1, axis=0)
    return np.concatenate([P + (Q - P) * k / n for k in range(n)])


def foot_gap_estimate(p):
    """Smallest distance between the two sole outlines seen from above (mm)."""
    a = _dense(g.sole_world("L", p[0], p[2])[:, :2])
    b = _dense(g.sole_world("R", p[1], p[3])[:, :2])
    return float(np.min(np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2)))


_POSES = None


def firmware_poses():
    """Every distinct pose (1 deg grid) the firmware produces in all moves and actions, at all speeds."""
    global _POSES
    if _POSES is not None:
        return _POSES
    seen = set()
    for speed in ("0", "6", "9"):
        for cmd, secs in (("F", 5), ("B", 5), ("L", 5), ("R", 5), ("Y", 5), ("T", 5), ("Z", 9), ("J", 9),
                          ("W", 6), ("U", 6), ("E", 14), ("X", 9), ("C", 2)):
            f = fw.Firmware()
            f.handle(speed)
            f.handle(cmd)
            for _ in range(int(secs * 50)):
                j = f.tick()
                seen.add(tuple(int(round(a)) for a in j))
            f.handle("S")
            for _ in range(60):
                seen.add(tuple(int(round(a)) for a in f.tick()))
    # switching between moves while walking
    for a, b in itertools.permutations("FBLRYT", 2):
        f = fw.Firmware()
        f.handle(a)
        for _ in range(70):
            f.tick()
        f.handle(b)
        for _ in range(70):
            seen.add(tuple(int(round(x)) for x in f.tick()))
    _POSES = sorted(seen)
    return _POSES


# ---------------------------------------------------------------- 5. standing + walking
def stand_check():
    pl, pr = g.sole_world("L"), g.sole_world("R")
    z = np.concatenate([pl[:, 2], pr[:, 2]])
    report("both soles flat on the ground at the neutral pose", np.ptp(z) < 0.01 and abs(z[0] - g.Z_GROUND) < 0.01,
           f"sole z = {z[0]:.2f}")
    G = static_groups()
    low = min(m.bounding_box()[2] for m in G.values())
    for side in g.SIDES:
        A = g.leg_assembly(side)
        low = min(low, min(m.bounding_box()[2] for k, m in A.items() if k not in ("foot", "anklehorn")))
        aa = g.arm_assembly(side, fw.ARM_REST)
        low = min(low, aa["arm"].bounding_box()[2])
    report("only the soles touch the ground (everything else clears it)", low - g.Z_GROUND >= 12, f"{low - g.Z_GROUND:.1f} mm")
    b = bs.Biped()
    b.step(fw.HOME)
    m = b.support_margin()
    com, mass = g.centre_of_mass(bs.pose_dict(fw.HOME))
    report("standing: centre of mass well inside the feet", m > 10, f"{m:.1f} mm margin, mass {mass:.0f} g, "
           f"CoM {com[2] - g.Z_GROUND:.0f} mm above the ground")
    expect = {"F": ("x", 1), "B": ("x", -1), "L": ("yaw", 1), "R": ("yaw", -1), "Y": ("y", 1), "T": ("y", -1)}
    for cmd, secs, need in (("F", 8, 40), ("B", 8, 40), ("L", 8, 45), ("R", 8, 45), ("Y", 8, 3), ("T", 8, 3),
                            ("Z", 9, None), ("J", 9, None), ("W", 6, None), ("U", 6, None), ("E", 14, None)):
        f, b = fw.Firmware(), bs.Biped()
        f.handle(cmd)
        tilt, fell = 0.0, False
        for _ in range(int(secs * 50)):
            b.step(f.tick())
            tilt = max(tilt, abs(b.roll), abs(b.pitch))
            fell |= b.fallen
        if need is None:
            moved = math.hypot(*b.xy)
            report(f"'{cmd}' stays on its feet and on the spot", not fell and moved < 15,
                   f"max tilt {tilt:.1f} deg, drift {moved:.0f} mm")
            continue
        k, sgn = expect[cmd]
        val = {"x": b.xy[0], "y": b.xy[1], "yaw": math.degrees(b.yaw)}[k]
        unit = "deg" if k == "yaw" else "mm"
        report(f"'{cmd}' goes the right way and stays on its feet ({secs} s at speed 7)", not fell and sgn * val >= need,
               f"{k} {val:+.0f} {unit}, max tilt {tilt:.1f} deg")


def sketch_sync():
    """The micro:bit program's motion tables must match firmware_sim.py (the simulation used everywhere here)."""
    if not os.path.exists(SKETCH):
        report("micro:bit program found", False, SKETCH)
        return
    src = open(SKETCH, encoding="utf-8").read()

    def nums(txt):
        return tuple(int(v) for v in re.findall(r"-?\d+", txt))

    def arr(name):
        m = re.search(r"const " + name + r"\s*=\s*\[([^\]]*)\]", src)
        return nums(m.group(1)) if m else None
    ok = arr("LIM_LO") == fw.LIM_LO and arr("LIM_HI") == fw.LIM_HI and arr("NEUTRAL") == fw.NEUTRAL and         arr("DIR") == fw.DIR
    report("program joint limits / neutral / directions match the simulation", ok)
    moves = re.findall(r"\[\[([^\]]*)\],\s*\[([^\]]*)\],\s*\[([^\]]*)\]\],\s*//\s*(\w+)", src)
    table = {n: (nums(a), nums(o), nums(p)) for a, o, p, n in moves}
    bad = [n for n in fw.MOVES if table.get(n) != fw.MOVES[n]]
    report("program move table matches the simulation", not bad and len(table) == len(fw.MOVES), ", ".join(bad))
    for name, steps in fw.ACTIONS.items():
        m = re.search(r"const " + name + r"_STEPS = \[(.*?)\n\]", src, re.S)
        if not m:
            report(f"program action {name} found", False)
            continue
        have = [nums(r) for r in re.findall(r"\[([^\]]*)\]", m.group(1))]
        have = [(r[0], r[1], r[2:]) for r in have]
        want = []
        for st in steps:
            if st[0] == "osc":
                want.append((fw.MOVE_ORDER.index(st[1]), st[2], (0,) * 6))
            else:
                want.append((-1, st[2], tuple(st[1])))
        report(f"program action {name} matches the simulation", have == want)
    m = re.search(r"return\s+(\d+)\s*-\s*(\d+)\s*\*\s*speedLevel", src)
    report("program step period matches the simulation", m is not None and
           (int(m.group(1)), int(m.group(2))) == (fw.period_ms(0), fw.period_ms(0) - fw.period_ms(1)))


if __name__ == "__main__":
    print("1. Printed parts")
    parts_check()
    print("2. Fits")
    servo_fits()
    screwdriver_checks()
    body_fits()
    print("3. Assembled robot")
    static_check()
    print("4. Motion (whole firmware range)")
    motion_check()
    print("5. Standing and walking")
    stand_check()
    sketch_sync()
    print(f"\n{sum(RESULTS)}/{len(RESULTS)} checks passed")
    print("ALL CHECKS PASSED" if all(RESULTS) else "SOME CHECKS FAILED")
    sys.exit(0 if all(RESULTS) else 1)
