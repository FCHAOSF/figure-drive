#!/usr/bin/env python3
"""fdm_geom —— 凸体距离/包络/支撑多边形工具。

所有距离都是"精确的表面间隙"：两个凸多面体（OBB）之间的最近距离，
在顶点-面、棱-棱两类特征上取最小即可精确求得（凸多面体的性质）。
球/胶囊用"球心到 OBB 的精确距离减半径"。
"""
import math
import numpy as np

EPS = 1e-9


def rot(axis, deg):
    a = deg * math.pi / 180.0
    c, s = math.cos(a), math.sin(a)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)
    if axis == "y":
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def T(R, t):
    """4x4 齐次变换。"""
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = t
    return M


def apply(M, p):
    q = M[:3, :3] @ np.asarray(p, float) + M[:3, 3]
    return q


class OBB:
    """有向包围盒：中心 c，姿态 R（列 = 本地轴在世界中的方向），半尺寸 h。"""
    __slots__ = ("c", "R", "h", "name", "mass", "pid", "path", "color", "grp")

    def __init__(self, c, R, h, name=""):
        self.c = np.asarray(c, float)
        self.R = np.asarray(R, float)
        self.h = np.asarray(h, float)
        self.name = name
        self.mass = 0.0
        self.pid = ""
        self.path = []
        self.color = "#888"
        self.grp = "exo"

    def corners(self):
        s = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float)
        return self.c + (s * self.h) @ self.R.T

    def edges(self):
        idx = [(0, 1), (0, 2), (0, 4), (1, 3), (1, 5), (2, 3), (2, 6), (3, 7),
               (4, 5), (4, 6), (5, 7), (6, 7)]
        # corners 顺序：(-,-,-),( -,-,+),(-,+,-),(-,+,+),(+,-,-),...
        C = self.corners()
        return [(C[i], C[j]) for i, j in idx]

    def radius(self):
        return float(np.linalg.norm(self.h))

    def aabb(self):
        C = self.corners()
        return C.min(0), C.max(0)


def pt_obb_dist(p, obb):
    """点到 OBB 的精确距离（内部返回 0）。"""
    d = np.asarray(p, float) - obb.c
    q = np.abs(obb.R.T @ d) - obb.h
    outside = np.maximum(q, 0.0)
    return float(np.linalg.norm(outside)), float(np.min(q))


def seg_seg_dist(p1, q1, p2, q2):
    """两线段最短距离（Ericson, Real-Time Collision Detection 5.1.9）。"""
    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2
    a = d1 @ d1
    e = d2 @ d2
    f = d2 @ r
    if a <= EPS and e <= EPS:
        return float(np.linalg.norm(p1 - p2))
    if a <= EPS:
        s, t = 0.0, min(max(f / e, 0.0), 1.0)
    else:
        c = d1 @ r
        if e <= EPS:
            t, s = 0.0, min(max(-c / a, 0.0), 1.0)
        else:
            b = d1 @ d2
            den = a * e - b * b
            s = min(max((b * f - c * e) / den, 0.0), 1.0) if abs(den) > EPS else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t, s = 0.0, min(max(-c / a, 0.0), 1.0)
            elif t > 1.0:
                t, s = 1.0, min(max((b - c) / a, 0.0), 1.0)
    c1 = p1 + d1 * s
    c2 = p2 + d2 * t
    return float(np.linalg.norm(c1 - c2))


def _sat(A, B):
    """返回 (分离标志, 若相交则最小穿透深度)。"""
    d = B.c - A.c
    axes = [A.R[:, i] for i in range(3)] + [B.R[:, i] for i in range(3)]
    for i in range(3):
        for j in range(3):
            c = np.cross(A.R[:, i], B.R[:, j])
            n = np.linalg.norm(c)
            if n > 1e-6:
                axes.append(c / n)
    sep = False
    pen = 1e9
    for a in axes:
        ra = float(np.sum(np.abs(a @ A.R) * A.h))
        rb = float(np.sum(np.abs(a @ B.R) * B.h))
        dist = abs(float(a @ d))
        ov = ra + rb - dist
        if ov <= 0.0:
            sep = True
            break
        pen = min(pen, ov)
    return sep, pen


def obb_obb_dist(A, B):
    """两 OBB 的精确表面间隙：分离时为正（顶点-面/棱-棱精确最小），
    相交时为负（SAT 最小重叠深度）。"""
    sep, pen = _sat(A, B)
    if not sep:
        return -float(pen)
    best = 1e9
    for p in A.corners():
        d, _ = pt_obb_dist(p, B)
        if d < best:
            best = d
            if best <= 0.0:
                break
    if best > 0.0:
        for p in B.corners():
            d, _ = pt_obb_dist(p, A)
            if d < best:
                best = d
                if best <= 0.0:
                    break
    if best > 0.0:
        for e1 in A.edges():
            for e2 in B.edges():
                d = seg_seg_dist(e1[0], e1[1], e2[0], e2[1])
                if d < best:
                    best = d
    return float(best)


class Sphere:
    __slots__ = ("c", "r", "name", "mass", "pid", "path", "color", "grp")

    def __init__(self, c, r, name=""):
        self.c = np.asarray(c, float)
        self.r = float(r)
        self.name = name
        self.mass = 0.0
        self.pid = ""
        self.path = []
        self.color = "#888"
        self.grp = "exo"


def sphere_obb_dist(s, obb):
    d, _ = pt_obb_dist(s.c, obb)
    return d - s.r


def sphere_sphere_dist(a, b):
    return float(np.linalg.norm(a.c - b.c)) - a.r - b.r


def capsule_spheres(p0, p1, r, n):
    """把胶囊离散成 n 个球（沿轴线均匀），用于与 OBB 求距。"""
    out = []
    for i in range(n):
        t = i / float(n - 1) if n > 1 else 0.0
        out.append(Sphere(np.asarray(p0, float) + (np.asarray(p1, float) - np.asarray(p0, float)) * t, r))
    return out


def convex_hull2(pts):
    ps = sorted(set((round(float(p[0]), 4), round(float(p[1]), 4)) for p in pts))
    if len(ps) < 3:
        return ps

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lo, up = [], []
    for p in ps:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(ps):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def poly_area(poly):
    if len(poly) < 3:
        return 0.0
    a = 0.0
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        a += x1 * y2 - x2 * y1
    return abs(a) * 0.5


def point_poly_margin(p, poly):
    """点到凸多边形的有符号裕度：内部为正（到最近边距离），外部为负。"""
    if len(poly) < 3:
        return -9999.0
    inside = True
    best = 1e9
    n = len(poly)
    # 统一成逆时针
    if poly_area(poly) > 0 and _ccw(poly) < 0:
        poly = list(reversed(poly))
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        ex, ey = bx - ax, by - ay
        px, py = p[0] - ax, p[1] - ay
        cross = ex * py - ey * px
        if cross < 0:
            inside = False
        ln = math.hypot(ex, ey) or 1e-9
        best = min(best, abs(cross) / ln)
    return best if inside else -best


def _ccw(poly):
    s = 0.0
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        s += x1 * y2 - x2 * y1
    return s
