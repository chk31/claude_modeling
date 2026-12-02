"""CadQuery 補助関数 (2D角R付きポリゴン, STL出力, 体積チェック)"""
import math
import os

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
STL_DIR = os.path.join(HERE, "stl")
PNG_DIR = os.path.join(HERE, "png")
DOC_DIR = os.path.join(HERE, "docs")
for _d in (STL_DIR, PNG_DIR, DOC_DIR):
    os.makedirs(_d, exist_ok=True)


def _v(p, plane):
    """2D 点 -> 3D Vector.  plane='YZ' (x=0) or 'XY' (z=0)"""
    if plane == "YZ":
        return cq.Vector(0, p[0], p[1])
    if plane == "XZ":
        return cq.Vector(p[0], 0, p[1])
    return cq.Vector(p[0], p[1], 0)


def rounded_polygon_wire(pts, radii, plane="YZ"):
    """
    頂点ごとに半径を指定した角R付きポリゴンの閉じたワイヤー。
    radii[i] = 0 なら角はそのまま。
    radii[i] = ("arc", (u, v)) なら 頂点 i -> i+1 の辺を (u, v) を通る円弧にする (角Rなし)。
    """
    arcs = {i: r[1] for i, r in enumerate(radii) if isinstance(r, tuple)}
    radii = [0 if isinstance(r, tuple) else r for r in radii]
    n = len(pts)
    corners = []  # (T_in, mid, T_out) or (P,)
    for i in range(n):
        p = pts[i]
        a = pts[i - 1]
        b = pts[(i + 1) % n]
        r = radii[i]
        if r <= 0:
            corners.append((p,))
            continue
        u1 = (a[0] - p[0], a[1] - p[1])
        u2 = (b[0] - p[0], b[1] - p[1])
        l1, l2 = math.hypot(*u1), math.hypot(*u2)
        u1 = (u1[0] / l1, u1[1] / l1)
        u2 = (u2[0] / l2, u2[1] / l2)
        cosang = max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1]))
        half = math.acos(cosang) / 2.0
        d = r / math.tan(half)
        t1 = (p[0] + u1[0] * d, p[1] + u1[1] * d)
        t2 = (p[0] + u2[0] * d, p[1] + u2[1] * d)
        bis = (u1[0] + u2[0], u1[1] + u2[1])
        lb = math.hypot(*bis)
        bis = (bis[0] / lb, bis[1] / lb)
        c = (p[0] + bis[0] * r / math.sin(half), p[1] + bis[1] * r / math.sin(half))
        m = (c[0] - bis[0] * r, c[1] - bis[1] * r)
        corners.append((t1, m, t2))
    # 隣り合う角Rが辺上で重ならないか確認
    def _dist(a, b):
        return math.hypot(b[0] - a[0], b[1] - a[1])
    for i in range(n):
        j = (i + 1) % n
        used = (_dist(pts[i], corners[i][-1]) if len(corners[i]) == 3 else 0.0) + \
               (_dist(pts[j], corners[j][0]) if len(corners[j]) == 3 else 0.0)
        if used > _dist(pts[i], pts[j]) + 1e-6:
            raise ValueError(f"fillet too large on edge {i}-{j}: {pts[i]} -> {pts[j]}")
    edges = []
    for i in range(n):
        cur = corners[i]
        nxt = corners[(i + 1) % n]
        if len(cur) == 3:
            edges.append(cq.Edge.makeThreePointArc(_v(cur[0], plane), _v(cur[1], plane), _v(cur[2], plane)))
        start = cur[-1]
        end = nxt[0]
        if i in arcs:
            edges.append(cq.Edge.makeThreePointArc(_v(start, plane), _v(arcs[i], plane), _v(end, plane)))
        elif math.hypot(end[0] - start[0], end[1] - start[1]) > 1e-6:
            edges.append(cq.Edge.makeLine(_v(start, plane), _v(end, plane)))
    return cq.Wire.assembleEdges(edges)


def extrude_profile_x(pts, radii, x0, x1):
    """YZ平面の角R付きポリゴンを X=x0..x1 に押し出したソリッド"""
    w = rounded_polygon_wire(pts, radii, "YZ")
    f = cq.Face.makeFromWires(w)
    s = cq.Solid.extrudeLinear(f, cq.Vector(x1 - x0, 0, 0))
    return s.translate(cq.Vector(x0, 0, 0))


def stadium_x(p1, p2, width, x0, x1):
    """YZ平面上の長穴 (p1-p2 間, 幅 width) を X=x0..x1 に押し出したソリッド"""
    r = width / 2.0
    dy, dz = p2[0] - p1[0], p2[1] - p1[1]
    L = math.hypot(dy, dz)
    s = cq.Workplane("XY").box(x1 - x0, L, width).edges("|X").fillet(r * 0.999)
    ang = math.degrees(math.atan2(dz, dy))
    s = s.rotate((0, 0, 0), (1, 0, 0), ang)
    cy, cz = (p1[0] + p2[0]) / 2.0, (p1[1] + p2[1]) / 2.0
    return s.translate(((x0 + x1) / 2.0, cy, cz)).val()


def cyl_x(y, z, d, x0, x1):
    return cq.Solid.makeCylinder(d / 2.0, x1 - x0, cq.Vector(x0, y, z), cq.Vector(1, 0, 0))


def teardrop_y(x, z, d, y0, y1, tip_dir=1):
    """Y方向に貫通するティアドロップ穴 (印刷時の上 = tip_dir*X 方向へ 45° で尖る)"""
    r = d / 2.0
    L = y1 - y0
    c = cq.Solid.makeCylinder(r, L, cq.Vector(x, y0, z), cq.Vector(0, 1, 0))
    sq = cq.Solid.makeBox(r, L, r, cq.Vector(-r / 2.0, 0, -r / 2.0))
    sq = sq.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 45)
    sq = sq.translate(cq.Vector(x + tip_dir * r / math.sqrt(2), y0, z))
    return c.fuse(sq).clean()


def export_stl(shape, name, tol=0.02, ang=0.15):
    path = os.path.join(STL_DIR, name)
    if isinstance(shape, cq.Workplane):
        shape = shape.val()
    cq.exporters.export(cq.Workplane().add(shape), path, tolerance=tol, angularTolerance=ang)
    return path


def bbox_dims(shape):
    bb = shape.BoundingBox()
    return bb.xlen, bb.ylen, bb.zlen


def inter_volume(a, b):
    try:
        return a.intersect(b).Volume()
    except Exception:
        return float("nan")


def to_print_pose(shape, rot):
    """rot: [(axis, deg), ...] を順に適用し、Zmin=0, XY中心=0 に置く"""
    s = shape
    for ax, deg in rot:
        s = s.rotate(cq.Vector(0, 0, 0), cq.Vector(*ax), deg)
    bb = s.BoundingBox()
    return s.translate(cq.Vector(-(bb.xmin + bb.xmax) / 2.0, -(bb.ymin + bb.ymax) / 2.0, -bb.zmin))
