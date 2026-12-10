#!/usr/bin/env python3
"""NAFSAN HUMANOID R1 - line-by-line Python copy of the micro:bit program's motion code.

Same moves, same key frames, same 50 Hz tick, same limits as MakeCode/robot.ts,
so check_fit.py can test every pose the robot will ever make and animate.py shows what the real robot does.
If you change a table in robot.ts, change it here too (check_fit.py compares the two files).
"""
import math

# joint order everywhere:  0 hip L, 1 hip R, 2 ankle L, 3 ankle R, 4 arm L, 5 arm R
NEUTRAL = (0, 0, 0, 0, 90, 90)          # all servos at 90 deg (calibrate pose: arms straight forward)
LIM_LO = (-30, -30, -30, -30, 5, 5)     # tested collision-free range (check_fit.py)
LIM_HI = (30, 30, 30, 30, 175, 175)
ARM_REST = 10
HOME = (0, 0, 0, 0, ARM_REST, ARM_REST)
TICK = 20.0
MAX_STEP = 4.0                          # deg per tick outside the moves
AVOID_CM = 20
FAILSAFE_MS = 700

# oscillator moves: amplitude, offset, phase (deg) per joint.  joint = O + A * sin(360 * phase + P)
#                     A                         O                            P
MOVES = {
    "WALK_F":  ((25, 25, 20, 20, 18, 18), (0, 0, 0, 0, 30, 30), (90, 90, 0, 0, 0, 180)),
    "WALK_B":  ((25, 25, 20, 20, 18, 18), (0, 0, 0, 0, 30, 30), (-90, -90, 0, 0, 180, 0)),
    "TURN_L":  ((20, 20, 20, 20, 15, 15), (0, 0, 0, 0, 25, 25), (-90, 90, 0, 0, 0, 180)),
    "TURN_R":  ((20, 20, 20, 20, 15, 15), (0, 0, 0, 0, 25, 25), (90, -90, 0, 0, 0, 180)),
    "MOON_L":  ((0, 0, 22, 22, 25, 25), (0, 0, 12, -12, 45, 45), (0, 0, 0, -120, 0, 180)),
    "MOON_R":  ((0, 0, 22, 22, 25, 25), (0, 0, 12, -12, 45, 45), (0, 0, 0, 120, 180, 0)),
    "SWING":   ((0, 0, 18, 18, 35, 35), (0, 0, 8, -8, 70, 70), (0, 0, 0, 0, 0, 180)),
    "BOUNCE":  ((0, 0, 14, 14, 45, 45), (0, 0, 14, -14, 110, 110), (0, 0, 90, 270, 90, 90)),
    "TWIST":   ((22, 22, 0, 0, 50, 50), (0, 0, 0, 0, 90, 90), (0, 0, 0, 0, 0, 180)),
}
MOVE_ORDER = ["WALK_F", "WALK_B", "TURN_L", "TURN_R", "MOON_L", "MOON_R", "SWING", "BOUNCE", "TWIST"]

# actions: list of steps.  ("osc", move, cycles)  or  ("pose", (6 joint angles), time x10 ms)
WAVE = [("pose", (0, 0, -8, -8, 10, 170), 50), ("pose", (0, 0, -8, -8, 10, 135), 25),
        ("pose", (0, 0, -8, -8, 10, 172), 25), ("pose", (0, 0, -8, -8, 10, 135), 25),
        ("pose", (0, 0, -8, -8, 10, 172), 25), ("pose", (0, 0, -8, -8, 10, 135), 25),
        ("pose", (0, 0, -8, -8, 10, 172), 25), ("pose", HOME, 50)]
HANDSUP = [("pose", (0, 0, 0, 0, 172, 172), 45), ("pose", (0, 0, 10, -10, 150, 150), 25),
           ("pose", (0, 0, 0, 0, 172, 172), 25), ("pose", (0, 0, 10, -10, 150, 150), 25),
           ("pose", (0, 0, 0, 0, 172, 172), 25), ("pose", HOME, 50)]
DANCE = [("osc", "TWIST", 2), ("osc", "SWING", 2), ("osc", "BOUNCE", 2),
         ("pose", (15, 15, 0, 0, 172, 10), 30), ("pose", (-15, -15, 0, 0, 10, 172), 30),
         ("pose", (15, 15, 0, 0, 172, 10), 30), ("pose", (-15, -15, 0, 0, 10, 172), 30),
         ("pose", (0, 0, 0, 0, 172, 172), 35), ("pose", HOME, 50)]
SWING_X4 = [("osc", "SWING", 4)]
BOUNCE_X4 = [("osc", "BOUNCE", 4)]
_R = (0, 0, 0, 0, ARM_REST, ARM_REST)
TEST = [("pose", (20, 0, 0, 0, 10, 10), 60), ("pose", _R, 40), ("pose", (0, 20, 0, 0, 10, 10), 60), ("pose", _R, 40),
        ("pose", (0, 0, 15, 0, 10, 10), 60), ("pose", _R, 40), ("pose", (0, 0, 0, 15, 10, 10), 60), ("pose", _R, 40),
        ("pose", (0, 0, 0, 0, 90, 10), 60), ("pose", _R, 40), ("pose", (0, 0, 0, 0, 10, 90), 60), ("pose", _R, 40)]
ACTIONS = {"WAVE": WAVE, "HANDSUP": HANDSUP, "DANCE": DANCE, "SWING_X4": SWING_X4, "BOUNCE_X4": BOUNCE_X4,
           "TEST": TEST}


def smooth(s):
    return 0.5 - 0.5 * math.cos(math.pi * s)


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def period_ms(speed):
    return 2200 - 130 * speed              # speed 1..10 -> 2070 .. 900 ms per step cycle


def osc_pose(name, phase):
    A, O, P = MOVES[name]
    return [O[i] + A[i] * math.sin(2 * math.pi * phase + math.radians(P[i])) for i in range(6)]


class Firmware:
    """The sketch's loop(), handle() and autoAvoid(), tick by tick."""

    def __init__(self):
        self.cur, self.tgt = list(HOME), list(HOME)
        self.speed = 7
        self.move = None                   # running oscillator move
        self.cycles = -1                   # -1 = until stopped
        self.phase = 0.0                   # cycles done (float)
        self.blend, self.bfrom = 1.0, list(HOME)
        self.action, self.ai = None, 0
        self.fstart, self.ffrom = 0.0, list(HOME)
        self.mode, self.astep, self.auntil = "MANUAL", 0, 0.0
        self.calibrating = False
        self.now = 0.0
        self.beeps = []

    # ---------------------------------------------------------------- helpers
    def start_move(self, name, cycles=-1):
        if self.move != name:
            self.bfrom, self.blend = list(self.cur), 0.0
            if self.move is None:
                self.phase = 0.0
        self.move, self.cycles = name, cycles

    def stop_move(self):
        self.move = None
        self.tgt = list(HOME)

    def stop_all(self):
        self.action = None
        self.calibrating = False
        self.stop_move()

    def start_action(self, name):
        self.move = None
        self.calibrating = False
        self.action, self.ai = ACTIONS[name], -1
        self.next_step()

    def next_step(self):
        self.ai += 1
        if self.ai >= len(self.action):
            self.action = None
            self.stop_move()
            return
        st = self.action[self.ai]
        if st[0] == "osc":
            self.move = None
            self.start_move(st[1], st[2])
            self.phase = 0.0
        else:
            self.move = None
            self.fstart, self.ffrom = self.now, list(self.cur)

    def drive(self, name):
        self.action = None
        self.calibrating = False
        self.start_move(name)

    # ---------------------------------------------------------------- commands
    def handle(self, c):
        if c.isdigit():
            self.speed = int(c) + 1
            return
        d = {"F": "WALK_F", "B": "WALK_B", "L": "TURN_L", "R": "TURN_R", "Y": "MOON_L", "T": "MOON_R"}
        if c in d:
            self.drive(d[c])
        elif c == "S":
            if self.mode == "MANUAL" and self.action is None:
                self.stop_move()
        elif c == "q":
            self.speed = 10
        elif c == "P":
            self.stop_all()
        elif c == "W":
            self.start_action("WAVE")
        elif c == "U":
            self.start_action("HANDSUP")
        elif c == "E":
            self.start_action("DANCE")
        elif c == "Z":
            self.start_action("SWING_X4")
        elif c == "J":
            self.start_action("BOUNCE_X4")
        elif c == "X":
            self.start_action("TEST")
        elif c == "C":
            self.stop_all()
            self.tgt = list(NEUTRAL)
            self.calibrating = True
        elif c == "A":
            self.mode, self.astep = "AVOID", 0
            self.beeps.append(self.now)
        elif c in ("M", "D"):
            self.mode = "MANUAL"
            self.stop_all()

    def avoid(self, dist_cm):
        if self.astep == 0:
            if 0 < dist_cm < AVOID_CM:
                self.beeps.append(self.now)
                self.drive("WALK_B")
                self.astep, self.auntil = 1, self.now + 3 * period_ms(self.speed)
            else:
                self.drive("WALK_F")
        elif self.astep == 1:
            if self.now > self.auntil:
                self.drive("TURN_L")             # the sketch picks left or right at random: left here
                self.astep, self.auntil = 2, self.now + 4 * period_ms(self.speed)
        elif self.astep == 2:
            if self.now > self.auntil:
                self.astep = 0

    # ---------------------------------------------------------------- 50 Hz tick
    def tick(self, dist_cm=400):
        self.now += TICK
        if self.mode == "AVOID" and self.action is None:
            self.avoid(dist_cm)
        if self.move is not None:
            T = period_ms(self.speed)
            self.phase += TICK / T
            if self.cycles >= 0 and self.phase >= self.cycles:
                self.phase = float(self.cycles)
                osc = osc_pose(self.move, self.phase)
                self.cur = [self.bfrom[i] + (osc[i] - self.bfrom[i]) * smooth(self.blend) for i in range(6)]
                if self.action is not None:
                    self.next_step()
                else:
                    self.stop_move()
            else:
                self.blend = min(1.0, self.blend + TICK / (0.25 * T))
                osc = osc_pose(self.move, self.phase)
                self.cur = [self.bfrom[i] + (osc[i] - self.bfrom[i]) * smooth(self.blend) for i in range(6)]
        elif self.action is not None:
            st = self.action[self.ai]
            s = min((self.now - self.fstart) / (st[2] * 10.0), 1.0)
            self.cur = [self.ffrom[i] + (st[1][i] - self.ffrom[i]) * smooth(s) for i in range(6)]
            if s >= 1:
                self.next_step()
        else:
            for i in range(6):
                self.cur[i] += clamp(self.tgt[i] - self.cur[i], -MAX_STEP, MAX_STEP)
        return [clamp(a, LIM_LO[i], LIM_HI[i]) for i, a in enumerate(self.cur)]


def servo_angle(i, joint, trim=0, direction=None):
    """Servo angle the sketch writes for a joint angle (DIR / TRIM as in the sketch)."""
    d = DIR[i] if direction is None else direction
    return clamp(90 + d * (joint - NEUTRAL[i]) + trim, 0, 180)


# servo direction: +1 when a bigger servo angle turns the horn anticlockwise seen from the horn side
DIR = (-1, -1, 1, 1, -1, 1)
