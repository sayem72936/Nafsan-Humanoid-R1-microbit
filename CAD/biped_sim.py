#!/usr/bin/env python3
"""NAFSAN HUMANOID R1 - quasi-static walking simulation.

The robot is a rigid body standing on the outlines of its two soles. For every set of joint angles:
  1. tilt (roll, pitch): the body settles to the nearest resting position, i.e. the orientation with
     the lowest centre of mass above the lowest sole point (local minimum, searched from the last tilt);
  2. yaw and position: the sole points that touch the floor (and touched it in the last step) do not
     slide - a 2D rigid fit of those points gives the new heading and position.
This is how a slow two-legged servo robot really moves: it rocks onto one foot, then the hips twist.
Used by check_fit.py (does every gait walk the right way, is it stable?) and animate.py (the video).
"""
import math

import numpy as np

import humanoid_generator as g

CONTACT = 0.6          # mm: a sole point this close to the floor touches it
LIMIT = 45.0           # deg: more tilt than this = the robot has fallen over
POSE_KEYS = ("hipL", "hipR", "ankL", "ankR", "armL", "armR")


def pose_dict(j):
    return dict(zip(POSE_KEYS, j))


def tilt_matrix(roll, pitch):
    return g.rot_y(pitch) @ g.rot_x(roll)


class Biped:
    def __init__(self):
        self.roll = self.pitch = 0.0
        self.yaw = 0.0                      # radians
        self.xy = np.zeros(2)
        self.prev = None                    # (world xy of the points, contact mask)
        self.R = np.eye(3)
        self.t = np.zeros(3)

    @staticmethod
    def body_points(j):
        p = pose_dict(j)
        pts = np.concatenate([g.sole_world("L", p["hipL"], p["ankL"]), g.sole_world("R", p["hipR"], p["ankR"])])
        com, _ = g.centre_of_mass(p)
        return pts, com

    @staticmethod
    def height(pts, com, roll, pitch):
        Rt = tilt_matrix(roll, pitch)
        z = pts @ Rt[2]
        return float(com @ Rt[2] - z.min())

    def settle(self, pts, com):
        r, p = self.roll, self.pitch
        h = self.height(pts, com, r, p)
        for step in (2.0, 1.0, 0.5, 0.25, 0.1):
            for _ in range(200):
                best = None
                for dr, dp in ((step, 0), (-step, 0), (0, step), (0, -step)):
                    rr, pp = r + dr, p + dp
                    if abs(rr) > LIMIT or abs(pp) > LIMIT:
                        continue
                    hh = self.height(pts, com, rr, pp)
                    if hh < h - 1e-6 and (best is None or hh < best[2]):
                        best = (rr, pp, hh)
                if best is None:
                    break
                r, p, h = best
        self.roll, self.pitch = r, p
        self.fallen = abs(r) >= LIMIT - 0.5 or abs(p) >= LIMIT - 0.5

    def step(self, j):
        """Advance to joint angles j (6 values). Returns (R, t) body -> world."""
        pts, com = self.body_points(j)
        self.settle(pts, com)
        Rt = tilt_matrix(self.roll, self.pitch)
        tp = pts @ Rt.T
        low = tp[:, 2].min()
        contact = tp[:, 2] < low + CONTACT
        load = np.zeros(len(tp))
        load[contact] = contact_loads(tp[contact], com @ Rt.T)
        if self.prev is not None:
            pw, pl = self.prev
            both = contact & (pl > 0)
            w = np.sqrt(load[both] * pl[both])          # points that carry weight now and before do not slide
            if both.sum() >= 1 and w.sum() > 1e-9:
                A = tp[both][:, :2]
                B = pw[both]
                w = w / w.sum()
                ca, cb = w @ A, w @ B
                a0, b0 = A - ca, B - cb
                spread = float(w @ (a0 ** 2).sum(1))
                if spread > 4.0:                         # the weight is spread out: solve the turn as well
                    self.yaw = math.atan2(float(w @ (a0[:, 0] * b0[:, 1] - a0[:, 1] * b0[:, 0])),
                                          float(w @ (a0[:, 0] * b0[:, 0] + a0[:, 1] * b0[:, 1])))
                Ry = np.array([[math.cos(self.yaw), -math.sin(self.yaw)], [math.sin(self.yaw), math.cos(self.yaw)]])
                self.xy = cb - Ry @ ca
        Ry = np.array([[math.cos(self.yaw), -math.sin(self.yaw)], [math.sin(self.yaw), math.cos(self.yaw)]])
        world_xy = tp[:, :2] @ Ry.T + self.xy
        self.prev = (world_xy, load)
        self.load = load
        self.R = g.rot_z(math.degrees(self.yaw)) @ Rt
        self.t = np.array([self.xy[0], self.xy[1], -low])
        self.contact = contact
        self.com_world = self.R @ com + self.t
        return self.R, self.t

    def support_margin(self):
        """Distance (mm) from the centre of mass to the edge of the support polygon (negative = outside)."""
        pw, pl = self.prev
        P = pw[pl > 0]
        c = self.com_world[:2]
        if len(P) < 3:
            return -1.0
        hull = _convex_hull(P)
        if len(hull) < 3:
            # a line of contact: distance to the segment, negative
            return -_seg_dist(c, hull[0], hull[-1])
        d = min(_edge_signed(c, hull[i], hull[(i + 1) % len(hull)]) for i in range(len(hull)))
        return d


def contact_loads(P, c):
    """Share the weight (total 1) between contact points P (n x 3, floor at the lowest z) so that the
    forces balance about the centre of mass c: smallest forces that do the job, none pulling."""
    n = len(P)
    if n == 0:
        return np.zeros(0)
    idx = np.arange(n)
    f = np.zeros(n)
    for _ in range(n):
        A = np.vstack([np.ones(len(idx)), P[idx, 0] - c[0], P[idx, 1] - c[1]])
        sol = np.linalg.lstsq(A, np.array([1.0, 0.0, 0.0]), rcond=None)[0]
        if (sol >= -1e-9).all() or len(idx) <= 1:
            f[:] = 0
            f[idx] = np.clip(sol, 0, None)
            break
        idx = idx[sol > 0]
    s = f.sum()
    return f / s if s > 0 else np.full(n, 1.0 / n)


def _convex_hull(P):
    pts = sorted(set(map(tuple, np.round(P, 4))))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 1e-9:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 1e-9:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def _edge_signed(c, a, b):
    ex, ey = b[0] - a[0], b[1] - a[1]
    L = math.hypot(ex, ey) or 1.0
    return ((c[0] - a[0]) * ey - (c[1] - a[1]) * ex) / L * -1.0


def _seg_dist(c, a, b):
    a, b, c = np.asarray(a), np.asarray(b), np.asarray(c)
    ab = b - a
    t = 0.0 if not ab.any() else max(0.0, min(1.0, float((c - a) @ ab / (ab @ ab))))
    return float(np.linalg.norm(c - (a + t * ab)))
