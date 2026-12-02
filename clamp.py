"""
パーツ2: インスタコード固定具 (くさびローラー式)

構成
  clamp_body   : 本体 (固定壁 + 天井板 + ランプ + 一体側壁 + 吊りリブ)   PLA
  clamp_cover  : 反対側の側壁 (M3 x 12 タッピング 3本で本体に固定)      PLA
  clamp_roller : ローラー芯 (Oリング P8 x 4 を巻く, M3 軸)                PLA
  clamp_pads   : 固定壁/天井用パッド 0.5mm (任意, TPU)                   TPU
  (AXLE_TYPE="printed" のとき clamp_pin / clamp_pin_cap も出力)

断面(YZ)を X 方向に押し出した 2.5D 形状なので、一体側壁をベッドに置いて
(使用時の X 軸 = 印刷の Z 軸) サポートなしで印刷できる。荷重はすべて YZ 面内
= 積層面内に流れるため、層間剥離方向の力がかからない。
"""
import math

import cadquery as cq

import config as C
from cqutil import (cyl_x, export_stl, extrude_profile_x, stadium_x, teardrop_y,
                    to_print_pose)

F_IN = C.INNER_FILLET
F_OUT = C.OUTER_FILLET
SCREW_EDGE = C.COVER_SCREW_PILOT_D / 2.0 + C.MIN_WALL + 1.0   # 下穴中心〜外形 の距離


# -----------------------------------------------------------------------------
# 断面
# -----------------------------------------------------------------------------
def _mirror(p):
    return (2 * C.Y_MID - p[0], p[1])


def _right_ramp_pts():
    """+Y 側ランプ: 天井角 -> 下端(内) -> 下端(外) -> 上端(外)"""
    return [
        ((C.y_ramp(C.Z_TOP_IN), C.Z_TOP_IN), C.SLOT_CORNER_R),
        ((C.y_ramp(C.Z_BOT), C.Z_BOT), F_OUT),
        ((C.Y_RAMP_OUT, C.Z_BOT), F_OUT),
        ((C.Y_RAMP_OUT, C.Z_TOP_OUT), F_OUT),
    ]


def _relief_seq():
    """固定壁-天井の内角: 角の外側へ食い込む R の逃げ溝 (A -> 円弧 -> B)"""
    r = C.CORNER_RELIEF_R
    ey, ez = C.CORNER_RELIEF_OFS
    cy, cz = C.Y_BACK_IN - ey, C.Z_TOP_IN + ez
    a = (C.Y_BACK_IN, cz - math.sqrt(r * r - ey * ey))
    b = (cy + math.sqrt(r * r - ez * ez), C.Z_TOP_IN)
    m = (cy - r / math.sqrt(2), cz + r / math.sqrt(2))
    return [(a, ("arc", m)), (b, 0)]


def _hanger_pts():
    h = C.HANGER_T / 2.0
    rt = h - 0.01
    return [
        ((C.HANGER_Y + h, C.Z_TOP_OUT), F_IN),
        ((C.HANGER_Y + h, C.HANGER_TOP_Z), rt),
        ((C.HANGER_Y - h, C.HANGER_TOP_Z), rt),
        ((C.HANGER_Y - h, C.Z_TOP_OUT), F_IN),
    ]


def profile(with_hanger=True):
    """スロットを含む断面 (Y, Z) と各頂点の角R"""
    ch = C.ENTRY_CHAMFER
    seq = []
    if C.ROLLER_SIDES == 1:
        seq += [
            ((C.Y_BACK_OUT, C.Z_BOT), F_OUT),
            ((C.Y_BACK_IN - ch, C.Z_BOT), 0),
            ((C.Y_BACK_IN, C.Z_BOT + ch), 0),
        ]
        seq += _relief_seq()
    else:
        left = [(_mirror(p), r) for p, r in reversed(_right_ramp_pts())]
        # left = 上端外, 下端外, 下端内, 天井角
        seq += left[1:]
    seq += _right_ramp_pts()
    if with_hanger:
        seq += _hanger_pts()
    seq += [((C.Y_BACK_OUT, C.Z_TOP_OUT), F_OUT)]
    pts = [p for p, _ in seq]
    radii = [r for _, r in seq]
    return pts, radii


def outline(with_hanger=True):
    """側壁/カバーの外形 (スロットを塞いだ形)"""
    seq = [((C.Y_BACK_OUT, C.Z_BOT), F_OUT), ((C.Y_RAMP_OUT, C.Z_BOT), F_OUT),
           ((C.Y_RAMP_OUT, C.Z_TOP_OUT), F_OUT)]
    if with_hanger:
        seq += _hanger_pts()
    seq += [((C.Y_BACK_OUT, C.Z_TOP_OUT), F_OUT)]
    return [p for p, _ in seq], [r for _, r in seq]


def axle_slots():
    """ローラー軸の傾斜長穴 (YZ) の端点リスト [(p_hi, p_lo), ...]"""
    hi = C.roller_center(C.T_HI)
    lo = C.roller_center(C.T_LO)
    slots = [(hi, lo)]
    if C.ROLLER_SIDES == 2:
        slots.append((_mirror(hi), _mirror(lo)))
    return slots


def screw_points():
    """カバー固定ねじ位置 (Y, Z)"""
    zt = C.Z_TOP_OUT - SCREW_EDGE
    zb = C.Z_BOT + SCREW_EDGE + 1.0
    pts = [(C.Y_RAMP_OUT - SCREW_EDGE, zt), (C.Y_RAMP_OUT - SCREW_EDGE, zb)]
    if C.ROLLER_SIDES == 1:
        # 固定壁側は逃げ溝を避けて天井板の中 (スロット上方)
        pts.append((C.Y_BACK_IN + 6.5, C.Z_TOP_IN + C.TOP_T / 2.0))
    else:
        pts += [_mirror(pts[0]), _mirror(pts[1])]
    return pts


# -----------------------------------------------------------------------------
# パーツ
# -----------------------------------------------------------------------------
def slot_void_pts():
    """スロット空間 (YZ)。下端は Z_BOT より下へ延長"""
    zb = C.Z_BOT - 2.0
    rc = C.SLOT_CORNER_R
    if C.ROLLER_SIDES == 1:
        rel = _relief_seq()
        pts = [(C.Y_BACK_IN, zb)] + [p for p, _ in rel] + [(C.y_ramp(C.Z_TOP_IN), C.Z_TOP_IN), (C.y_ramp(zb), zb)]
        return pts, [0] + [r for _, r in rel] + [rc, 0]
    left_top = _mirror((C.y_ramp(C.Z_TOP_IN), C.Z_TOP_IN))
    left_bot = _mirror((C.y_ramp(zb), zb))
    pts = [left_bot, left_top, (C.y_ramp(C.Z_TOP_IN), C.Z_TOP_IN), (C.y_ramp(zb), zb)]
    return pts, [0, rc, rc, 0]


def _quarter_face(o, n_dir, r):
    """側壁(X=-xi)とスロット面の内角を埋める 1/4 凹R断面。o: 角の点(3D), n_dir: 空間側の法線(YZ)"""
    V = cq.Vector
    e = 0.05  # 本体側へ少し食い込ませて確実に結合
    ox = V(1, 0, 0)
    nv = V(0, n_dir[0], n_dir[1])
    O = o - nv * e - ox * e
    P = o + nv * r - ox * e
    Q = o + ox * r - nv * e
    M = o + nv * (r - r / math.sqrt(2)) + ox * (r - r / math.sqrt(2))
    w = cq.Wire.assembleEdges([cq.Edge.makeLine(O, P), cq.Edge.makeThreePointArc(P, M, Q),
                               cq.Edge.makeLine(Q, O)])
    return cq.Face.makeFromWires(w)


def _corner_fillet_strip(xi):
    """一体側壁とスロット内面 (固定壁・天井・ランプ・天井角R) の内角に R=INNER_FILLET を足す材"""
    from cqutil import rounded_polygon_wire
    pts, radii = slot_void_pts()
    wire = rounded_polygon_wire(pts, radii, "YZ")
    face = cq.Face.makeFromWires(wire)
    col = cq.Solid.extrudeLinear(face, cq.Vector(1, 0, 0))
    r = F_IN
    strips = []
    for e in wire.Edges():
        p0, p1 = e.startPoint(), e.endPoint()
        if max(p0.z, p1.z) < C.Z_BOT - 0.5:
            continue  # 延長した下辺
        if e.geomType() == "LINE":
            d = p1 - p0
            n = cq.Vector(0, -d.z, d.y).normalized()
            mid = (p0 + p1) * 0.5
            if not col.isInside(mid + n * 0.2 + cq.Vector(0.5, 0, 0)):
                n = n * -1
            q = _quarter_face(cq.Vector(-xi, p0.y, p0.z), (n.y, n.z), r)
            strips.append(cq.Solid.extrudeLinear(q, cq.Vector(0, d.y, d.z)))
        else:
            rad = e.radius()
            if abs(rad - C.CORNER_RELIEF_R) < 1e-6 and C.ROLLER_SIDES == 1 and p0.y < C.Y_MID:
                continue  # 逃げ溝は対象外
            c = e.arcCenter()
            u = (c - p0).normalized()
            q = _quarter_face(cq.Vector(-xi, p0.y, p0.z), (u.y, u.z), r)
            a0 = math.atan2(p0.z - c.z, p0.y - c.y)
            a1 = math.atan2(p1.z - c.z, p1.y - c.y)
            da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
            ax0 = cq.Vector(-xi, c.y, c.z)
            ax1 = ax0 + cq.Vector(1 if da > 0 else -1, 0, 0)
            strips.append(cq.Solid.revolve(q, abs(math.degrees(da)), ax0, ax1))
    strip = strips[0]
    for s_ in strips[1:]:
        strip = strip.fuse(s_)
    keep = cq.Solid.makeBox(4 * xi, 400, 400, cq.Vector(-2 * xi, -200, C.Z_BOT))
    return strip.intersect(keep).clean()


def make_body(inner_w=C.INNER_W, with_hanger=True):
    xi = inner_w / 2.0
    pts, radii = profile(with_hanger)
    core = extrude_profile_x(pts, radii, -xi, xi)
    opts, oradii = outline(with_hanger)
    side = extrude_profile_x(opts, oradii, -xi - C.SIDE_WALL_T, -xi)
    body = core.fuse(side).clean()

    # 一体側壁とスロット内面の内角に R3 (印刷時はベッド側の内角 = 上向き凹Rで印刷可)
    # スロット空間の柱を作り、その端面の凸エッジを R3 で丸めた差分 = 内角フィレット材
    body = body.fuse(_corner_fillet_strip(xi)).clean()

    # 差し込み口: 側壁内側下端の面取り
    ch = C.ENTRY_CHAMFER
    tri = cq.Workplane("XZ").polyline([(-xi - 0.01, C.Z_BOT - 0.01), (-xi + ch, C.Z_BOT - 0.01),
                                       (-xi - 0.01, C.Z_BOT + ch)]).close()
    wedge = tri.extrude(-(C.Y_RAMP_OUT - C.Y_BACK_OUT + 2)).translate((0, C.Y_BACK_OUT - 1, 0)).val()
    body = body.cut(wedge)

    # 軸の傾斜長穴
    for hi, lo in axle_slots():
        body = body.cut(stadium_x(hi, lo, C.AXLE_SLOT_W, -xi - C.SIDE_WALL_T - 1, -xi + 0.01))
    # カバー固定の下穴 (開放側から)
    for (y, z) in screw_points():
        body = body.cut(cyl_x(y, z, C.COVER_SCREW_PILOT_D, xi - C.COVER_SCREW_DEPTH, xi + 1))
    # 吊り穴 (ティアドロップ: 印刷時の上 = +X) と両端の面取り
    if with_hanger:
        y0 = C.HANGER_Y - C.HANGER_T / 2.0
        y1 = C.HANGER_Y + C.HANGER_T / 2.0
        for x in C.HANG_HOLE_XS:
            body = body.cut(teardrop_y(x, C.HANGER_HOLE_Z, C.HANG_HOLE_D, y0 - 1, y1 + 1))
            r0 = C.HANGER_HOLE_R + C.HANGER_HOLE_CHAMFER
            for yy, dirn in ((y0, 1), (y1, -1)):
                # 面から 1mm 外 (半径 r0+1) -> 面から CH 内 (半径 R) の 45° 円錐
                cone = cq.Solid.makeCone(r0 + 1.0, C.HANGER_HOLE_R - 0.01, C.HANGER_HOLE_CHAMFER + 1.01,
                                         cq.Vector(x, yy - dirn * 1.0, C.HANGER_HOLE_Z), cq.Vector(0, dirn, 0))
                body = body.cut(cone)
    return body.clean()


def make_cover(inner_w=C.INNER_W):
    xi = inner_w / 2.0
    opts, oradii = outline(False)
    cov = extrude_profile_x(opts, oradii, xi, xi + C.COVER_T)
    ch = C.ENTRY_CHAMFER
    tri = cq.Workplane("XZ").polyline([(xi + 0.01, C.Z_BOT - 0.01), (xi - ch, C.Z_BOT - 0.01),
                                       (xi + 0.01, C.Z_BOT + ch)]).close()
    cov = cov.cut(tri.extrude(-(C.Y_RAMP_OUT - C.Y_BACK_OUT + 2)).translate((0, C.Y_BACK_OUT - 1, 0)).val())
    for hi, lo in axle_slots():
        cov = cov.cut(stadium_x(hi, lo, C.AXLE_SLOT_W, xi - 1, xi + C.COVER_T + 1))
    for (y, z) in screw_points():
        cov = cov.cut(cyl_x(y, z, C.COVER_SCREW_CLEAR_D, xi - 1, xi + C.COVER_T + 1))
    return cov.clean()


def make_roller(length=C.ROLLER_LEN, n_oring=C.ORING_COUNT):
    """ローラー芯 (軸 = X)。Oリング溝は上側フランクを45°にして立てて印刷可"""
    rc = C.ROLLER_CORE_D / 2.0
    rg = C.ORING_GROOVE_D / 2.0
    rb = C.AXLE_BORE_D / 2.0
    dep = rc - rg
    ch = C.ROLLER_END_CHAMFER
    # 回転断面 (r, z), 軸 = Z で作ってから X に向ける
    prof = [(rb, 0), (rc - ch, 0), (rc, ch)]
    n = n_oring
    for i in range(n):
        zc = length * (i + 0.5) / n
        z0 = zc - C.ORING_GROOVE_W / 2.0
        prof += [(rc, z0), (rg, z0), (rg, z0 + C.ORING_GROOVE_W), (rc, z0 + C.ORING_GROOVE_W + dep)]
    prof += [(rc, length - ch), (rc - ch, length), (rb, length)]
    sol = (cq.Workplane("XZ").polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0)).val())
    return sol


def roller_in_use(length=C.ROLLER_LEN, t=C.INST_T_NOM, side=+1, n_oring=C.ORING_COUNT):
    """使用位置のローラー芯 と Oリング (トーラス)"""
    core = make_roller(length, n_oring)
    core = core.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 90)  # Z軸 -> X軸
    yc, zc = C.roller_center(t)
    if side < 0:
        yc = 2 * C.Y_MID - yc
    core = core.translate(cq.Vector(-length / 2.0, yc, zc))
    orings = None
    for i in range(n_oring):
        xc = -length / 2.0 + length * (i + 0.5) / n_oring
        tor = cq.Solid.makeTorus(C.ROLLER_R - C.ORING_CS / 2.0, C.ORING_CS / 2.0,
                                 cq.Vector(xc, yc, zc), cq.Vector(1, 0, 0))
        orings = tor if orings is None else orings.fuse(tor)
    return core, orings


def make_pads(inner_w=C.INNER_W):
    """TPU パッド (平置き用に Z=0..PAD_T)。固定壁用 / 天井用"""
    xi = inner_w / 2.0
    w = 2 * xi - F_IN - 1.0
    pads = []
    if C.ROLLER_SIDES == 1:
        h_back = (0 - C.Z_BOT) - C.ENTRY_CHAMFER - F_IN - 1.0
        pads.append(("pad_back", cq.Solid.makeBox(w, h_back, C.PAD_T)))
    y0 = 0.0 if C.ROLLER_SIDES == 1 else C.Y_MID - C.INST_T_MAX / 2.0
    pads.append(("pad_top", cq.Solid.makeBox(w, C.INST_T_MAX - F_IN, C.PAD_T)))
    return pads


def make_pin():
    """印刷ピン (AXLE_TYPE='printed' 用)。D カットで寝かせて印刷"""
    L = C.SIDE_WALL_T + C.INNER_W + C.COVER_T + C.AXLE_PROTRUDE
    r = C.AXLE_D / 2.0
    head_r = r + 2.5
    pin = cq.Solid.makeCylinder(r, L + 3, cq.Vector(0, 0, 0), cq.Vector(1, 0, 0))
    head = cq.Solid.makeCylinder(head_r, 3, cq.Vector(-3, 0, 0), cq.Vector(1, 0, 0))
    pin = pin.fuse(head)
    cut = r * math.sin(math.radians(45))
    pin = pin.cut(cq.Solid.makeBox(L + 20, 2 * head_r + 2, head_r, cq.Vector(-10, -head_r - 1, -cut - head_r)))
    cap = cq.Workplane("XY").circle(head_r).circle(r - 0.08).extrude(4).val()
    return pin, cap


# -----------------------------------------------------------------------------
def build(export=True):
    body = make_body()
    cover = make_cover()
    roller = make_roller()
    parts = {"clamp_body": body, "clamp_cover": cover}
    if export:
        # 印刷姿勢: 本体 = 一体側壁をベッドへ (X -> Z) / カバー = 外面をベッドへ / ローラー = 立てる
        export_stl(to_print_pose(body, [((0, 1, 0), -90)]), "clamp_body.stl")
        export_stl(to_print_pose(cover, [((0, 1, 0), -90)]), "clamp_cover.stl")
        export_stl(to_print_pose(roller, []), "clamp_roller.stl")
        pads = make_pads()
        comp = None
        off = 0.0
        for name, p in pads:
            p = p.translate(cq.Vector(0, off, 0))
            off += p.BoundingBox().ylen + 5.0
            comp = p if comp is None else comp.fuse(p)
        export_stl(to_print_pose(comp, []), "clamp_pads_tpu.stl")
        if C.AXLE_TYPE == "printed":
            pin, cap = make_pin()
            export_stl(to_print_pose(pin, []), "clamp_pin.stl")
            export_stl(to_print_pose(cap, []), "clamp_pin_cap.stl")
    return parts


if __name__ == "__main__":
    ps = build()
    for k, v in ps.items():
        bb = v.BoundingBox()
        print(k, f"{bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}", f"vol={v.Volume()/1000:.1f}cm3", v.isValid())
