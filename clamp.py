"""
パーツ2: インスタコード固定具 (カムクリート式・前から差し込み)

構成
  clamp_body : 本体ヨーク (背板 + 左右カム室 + 天井ブリッジ + 吊り穴×2)   PLA, 1部品
  clamp_cam  : 対数らせんカム 右・左 各1 (鏡像)                         TPU 95A
  clamp_pad  : 背板パッド 0.5mm (任意)                                    TPU / フェルト
  金物       : M4×35 キャップボルト ×2, M4 ナット ×2, M4 ナイロンナット ×2, M4 ワッシャー ×4

しくみ
  ・カムは背板から前へ片持ちで出したボルトを軸に回る (軸 = Y)。
  ・前から押し込むと、ネックの側面の角がカム前面の面取りを押してカムが開く。
  ・手を離すとネックが自重でわずかに下がり、側面の摩擦でカムが閉じる向きに回る。
    らせんの圧力角 ψ が tan(ψ) < μ を満たすので、重いほど強く挟む (自己ロック)。
  ・カムは重心が軸より内側にあり、自重で常にネックへ軽く触れている。
  ・外すときは少し持ち上げる → カムが開く → 手前へ引き抜く。

印刷
  本体は背面(背板)をベッドに置く。断面はすべて XZ 面 = 積層面なので、吊り荷重・挟み力は
  すべて層の面内で受ける (層間に引張がかからない)。カム軸穴・吊り穴は縦穴になる。
"""
import math

import cadquery as cq

import config as C
from cqutil import export_stl, rounded_polygon_wire, to_print_pose

V = cq.Vector
K_SP = C.TAN_PSI
PRINT_ROT = [((1, 0, 0), 90)]   # 使用姿勢 +Y → 印刷 +Z (背面がベッド)


# -----------------------------------------------------------------------------
# カム
# -----------------------------------------------------------------------------
def spiral_range():
    m = math.radians(C.CAM_SPIRAL_MARGIN_DEG)
    return C.PHI_C - C.DELTA_REST - m, C.PHI_C - C.DELTA_OPEN + m


def spiral_r(theta):
    return C.CAM_R_HI * math.exp(K_SP * (C.PHI_C - theta))


def cam_outline_2d(delta=0.0, n=60):
    """プロット用: 右カムの外形 (らせん扇形 + ボス + 突起) の点列 [(x, z)]。delta 回転後, 絶対座標"""
    ta, tb = spiral_range()
    pts = [(0.0, 0.0)]
    for i in range(n + 1):
        t = ta + (tb - ta) * i / n
        r = spiral_r(t)
        pts.append((r * math.cos(t), r * math.sin(t)))
    hub = [(C.CAM_HUB_R * math.cos(2 * math.pi * i / 48), C.CAM_HUB_R * math.sin(2 * math.pi * i / 48)) for i in range(49)]
    a = math.radians(C.LUG_ANGLE)
    ca, sa = math.cos(a), math.sin(a)
    h = C.CAM_LUG_W / 2.0
    r1 = C.CAM_HUB_R + C.CAM_LUG_L
    lug = [(r0 * ca - s * sa, r0 * sa + s * ca) for r0, s in ((0, -h), (r1, -h), (r1, h), (0, h), (0, -h))]
    out = []
    cd, sd = math.cos(delta), math.sin(delta)
    for poly in (pts + [pts[0]], hub, lug):
        out.append([(C.PIVOT_X + x * cd - z * sd, C.PIVOT_Z + x * sd + z * cd) for x, z in poly])
    return out


def _leadin_cutter():
    ta, tb = spiral_range()
    n = 48
    pts = []
    for i in range(n + 1):
        t = ta + (tb - ta) * i / n
        r = spiral_r(t)
        pts.append(V(r * math.cos(t), C.CAM_T, r * math.sin(t)))
    path = cq.Wire.assembleEdges([cq.Edge.makeSpline(pts)])
    p0 = pts[0]
    t0 = (pts[1] - pts[0]).normalized()
    # 外向き法線 (XZ 面内, 軸から離れる側)
    nrm = V(t0.z, 0, -t0.x)
    if nrm.dot(V(p0.x, 0, p0.z)) < 0:
        nrm = nrm * -1
    L = C.CAM_LEADIN
    y = V(0, 1, 0)
    A = p0 - nrm * L + y * 0.02
    Cc = p0 - y * L + nrm * 0.02
    D = p0 + nrm * 2.0 + y * 2.0
    tri = cq.Wire.assembleEdges([cq.Edge.makeLine(A, Cc), cq.Edge.makeLine(Cc, D), cq.Edge.makeLine(D, A)])
    return cq.Solid.sweep(tri, [], path, makeSolid=True, isFrenet=False)


def make_cam_local():
    """右カム。軸 = 原点を通る Y 軸、Y = 0..CAM_T、δ = 0 の姿勢"""
    ta, tb = spiral_range()
    n = 48
    sp = []
    for i in range(n + 1):
        t = ta + (tb - ta) * i / n
        r = spiral_r(t)
        sp.append(V(r * math.cos(t), 0, r * math.sin(t)))
    o = V(0, 0, 0)
    w = cq.Wire.assembleEdges([cq.Edge.makeLine(o, sp[0]), cq.Edge.makeSpline(sp),
                               cq.Edge.makeLine(sp[-1], o)])
    sector = cq.Solid.extrudeLinear(cq.Face.makeFromWires(w), V(0, C.CAM_T, 0))
    hub = cq.Solid.makeCylinder(C.CAM_HUB_R, C.CAM_T, V(0, 0, 0), V(0, 1, 0))
    r1 = C.CAM_HUB_R + C.CAM_LUG_L
    lug = cq.Solid.makeBox(r1, C.CAM_T, C.CAM_LUG_W, V(0, 0, -C.CAM_LUG_W / 2.0))
    lug = lug.rotate(V(0, 0, 0), V(0, 1, 0), -C.LUG_ANGLE)
    cam = sector.fuse(hub).fuse(lug).clean()
    # 外形の縦稜線 (|Y) を R で丸める
    ys = [e for e in cam.Edges() if abs(e.BoundingBox().ylen - C.CAM_T) < 1e-6 and e.BoundingBox().xlen < 1e-6
          and e.BoundingBox().zlen < 1e-6]
    cam = cam.fillet(C.CAM_EDGE_R, ys)
    # 前面 (Y = CAM_T) のらせん側の稜線に差し込みガイドの 45° 面取り
    # (三角形断面をらせんに沿ってスイープしたカッターで削る)
    cam = cam.cut(_leadin_cutter())
    cam = cam.cut(cq.Solid.makeCylinder(C.PIVOT_BORE_D / 2.0, C.CAM_T + 2, V(0, -1, 0), V(0, 1, 0)))
    return cam.clean()


def cam_in_use(delta, side=+1, cam=None):
    """使用位置のカム。side=+1 右, -1 左 (鏡像)。delta は閉じる向きを正 [rad]"""
    c = make_cam_local() if cam is None else cam
    c = c.rotate(V(0, 0, 0), V(0, 1, 0), -math.degrees(delta))   # x-z 面で反時計回り
    c = c.translate(V(C.PIVOT_X, C.CAM_Y0, C.PIVOT_Z))
    if side < 0:
        c = c.mirror("YZ")
    return c


# -----------------------------------------------------------------------------
# 本体
# -----------------------------------------------------------------------------
def _xz(pts, radii, y0, y1):
    w = rounded_polygon_wire(pts, radii, "XZ")
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(w), V(0, y1 - y0, 0)).translate(V(0, y0, 0))


def _rrect(x0, x1, z0, z1, r):
    return [(x0, z0), (x1, z0), (x1, z1), (x0, z1)], [r] * 4


def cavity_bounds():
    """右カム室 (x0, x1, z0, z1): カムの全可動範囲 + すき間"""
    xs, zs = [], []
    for i in range(31):
        d = C.DELTA_OPEN - math.radians(3) + (C.DELTA_REST - C.DELTA_OPEN + math.radians(6)) * i / 30
        for poly in cam_outline_2d(d):
            for x, z in poly:
                xs.append(x)
                zs.append(z)
    cl = C.CAVITY_CLEAR
    return C.X_SLOT - 2.0, max(xs) + cl, min(zs) - cl, min(0.0, max(zs) + cl)


def body_extents():
    x0, x1, z0, z1 = cavity_bounds()
    return x1 + C.WALL, z0 - C.FLOOR_T, C.HANGER_TOP_Z


_BLOCKS = {}


def _stop_blocks():
    """カム突起のストッパー (右側)。限界角 + CAM_STOP_GAP_DEG で突起が当たる位置を二分法で決める"""
    if "b" in _BLOCKS:
        return _BLOCKS["b"]
    rin = C.CAM_STOP_R_IN
    rout = C.CAM_HUB_R + C.CAM_LUG_L + 15.0
    gap = math.radians(C.CAM_STOP_GAP_DEG)
    x0, x1, z0, z1 = cavity_bounds()
    keep = cq.Solid.makeBox(x1 - x0 + 0.1, C.CAM_Y1 - C.Y_BACK_IN, z1 - z0 + 0.1, V(x0 + 2.0, C.Y_BACK_IN, z0 - 0.05))
    cam = make_cam_local()

    def block(ang):
        b = cq.Solid.makeBox(rout - rin, C.CAM_Y1 - C.Y_BACK_IN, C.CAM_LUG_W, V(rin, C.Y_BACK_IN, -C.CAM_LUG_W / 2.0))
        b = b.rotate(V(0, 0, 0), V(0, 1, 0), -math.degrees(ang)).translate(V(C.PIVOT_X, 0, C.PIVOT_Z))
        return b.intersect(keep)

    blocks = []
    for lim, sgn in ((C.DELTA_REST, +1), (C.DELTA_OPEN, -1)):
        c = cam_in_use(lim + sgn * gap, +1, cam)
        base = math.radians(C.LUG_ANGLE) + lim
        lo, hi = 0.0, math.radians(90)          # 突起中心からのずれ: lo = 当たる, hi = 当たらない
        for _ in range(16):
            mid = (lo + hi) / 2.0
            if c.intersect(block(base + sgn * mid)).Volume() > 1e-3:
                lo = mid
            else:
                hi = mid
        blocks.append(block(base + sgn * hi))
    _BLOCKS["b"] = blocks
    return blocks


def make_body():
    xo, zb, zt = body_extents()
    cx0, cx1, cz0, cz1 = cavity_bounds()
    sil_pts, sil_r = _rrect(-xo, xo, zb, zt, C.BODY_CORNER_R)
    back = _xz(sil_pts, sil_r, C.Y_BACK_OUT, C.Y_BACK_IN)
    # 前側: 正面視で「∩」の一筆書き断面 (左右カム室 + 差し込み口 を一続きの開口に, 全角R)
    r, rb, rm = C.OPENING_CORNER_R, C.BODY_CORNER_R, C.SLOT_MOUTH_R
    fp = [(xo, zb), (xo, zt), (-xo, zt), (-xo, zb), (-C.X_SLOT, zb), (-C.X_SLOT, cz0), (-cx1, cz0), (-cx1, 0.0),
          (cx1, 0.0), (cx1, cz0), (C.X_SLOT, cz0), (C.X_SLOT, zb)]
    fr = [rb, rb, rb, rb, rm, rm, r, r, r, r, rm, rm]
    front = _rounded_front_extrude(fp, fr, C.Y_BACK_IN - 0.01, C.FRONT_Y, C.FRONT_EDGE_R)
    body = back.fuse(front).clean()
    # ストッパー
    for b in _stop_blocks():
        body = body.fuse(b).fuse(b.mirror("YZ"))
    body = body.clean()
    # 背面 (ベッド面) の稜線は面取り
    try:
        es = [e for e in body.Edges() if abs(e.BoundingBox().ymax - C.Y_BACK_OUT) < 1e-6
              and abs(e.BoundingBox().ymin - C.Y_BACK_OUT) < 1e-6]
        body = body.chamfer(C.BACK_EDGE_CHAMFER, None, es)
    except Exception:
        pass
    # 吊り穴 + フック用ポケット
    yh, ht = C.HANGER_Y, C.HANGER_T / 2.0
    for x in C.HANG_HOLE_XS:
        w = C.HOOK_POCKET_W / 2.0
        p_back = cq.Solid.makeBox(2 * w, C.HOOK_POCKET_REACH - ht, 50,
                                  V(x - w, yh - C.HOOK_POCKET_REACH, C.HOOK_POCKET_FLOOR))
        p_front = cq.Solid.makeBox(2 * w, C.FRONT_Y + 5 - (yh + ht), 50, V(x - w, yh + ht, C.HOOK_POCKET_FLOOR))
        for p in (p_back, p_front):
            p = cq.Workplane().add(p).edges("|Z").fillet(w - 0.01).val()
            body = body.cut(p)
        body = body.cut(cq.Solid.makeCylinder(C.HANGER_HOLE_R, 40, V(x, yh - 20, C.HANGER_HOLE_Z), V(0, 1, 0)))
        rc = C.HANGER_HOLE_R + 1.2
        for yy, d in ((yh - ht, 1), (yh + ht, -1)):
            body = body.cut(cq.Solid.makeCone(rc + 1.0, C.HANGER_HOLE_R - 0.01, 2.21,
                                              V(x, yy - d * 1.0, C.HANGER_HOLE_Z), V(0, d, 0)))
    # カム軸穴 + 背面のボルト頭ザグリ
    for s in (+1, -1):
        px = s * C.PIVOT_X
        body = body.cut(cq.Solid.makeCylinder(C.PIVOT_HOLE_D / 2.0, 30, V(px, C.Y_BACK_OUT - 1, C.PIVOT_Z), V(0, 1, 0)))
        body = body.cut(cq.Solid.makeCylinder(C.PIVOT_HEAD_D / 2.0 + 0.4, C.PIVOT_HEAD_H + 1.2,
                                              V(px, C.Y_BACK_OUT - 1, C.PIVOT_Z), V(0, 1, 0)))
    return body.clean()


def _rounded_front_extrude(pts, radii, y0, y1, r):
    """XZ 断面を y0..y1 に押し出し、前端 (y1) の稜線 1 周を半径 r で丸める。
    「角 − 1/4 円」の断面を、直線辺は押し出し・円弧辺は回転で稜線に沿わせたカッターで削る
    (OCC のフィレットは内角R と前面R が重なる箇所で壊れるため)。"""
    w = rounded_polygon_wire(pts, radii, "XZ")
    face = cq.Face.makeFromWires(w)
    body = cq.Solid.extrudeLinear(face, V(0, y1 - y0, 0)).translate(V(0, y0, 0))
    probe = cq.Solid.extrudeLinear(face, V(0, 1, 0))
    yv = V(0, 1, 0)
    eps = 0.05

    def profile(p, nrm):
        o = V(p.x, y1, p.z)
        c = o - nrm * r - yv * r
        pts_ = [c + yv * r, o - nrm * r + yv * eps, o + nrm * eps + yv * eps, o + nrm * eps - yv * r, c + nrm * r]
        pm = c + (nrm + yv).normalized() * r
        es = [cq.Edge.makeLine(pts_[i], pts_[i + 1]) for i in range(4)]
        es.append(cq.Edge.makeThreePointArc(pts_[4], pm, pts_[0]))
        return cq.Face.makeFromWires(cq.Wire.assembleEdges(es))

    def outward(p, d):
        n = V(d.z, 0, -d.x).normalized()
        return n * -1 if probe.isInside(p + n * 0.3 + V(0, 0.5, 0)) else n

    pieces = []
    for e in w.Edges():
        p0, p1 = e.startPoint(), e.endPoint()
        if e.geomType() == "LINE":
            d = p1 - p0
            pieces.append(cq.Solid.extrudeLinear(profile(p0, outward(p0, d.normalized())), d))
        else:
            c = e.arcCenter()
            u = (p0 - c).normalized()
            n0 = u if not probe.isInside(p0 + u * 0.3 + V(0, 0.5, 0)) else u * -1
            a0 = math.atan2(p0.z - c.z, p0.x - c.x)
            a1 = math.atan2(p1.z - c.z, p1.x - c.x)
            da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
            # X-Z 面で反時計回り (da>0) は -Y 軸まわりの正回転
            ax = V(c.x, 0, c.z)
            pieces.append(cq.Solid.revolve(profile(p0, n0), abs(math.degrees(da)), ax,
                                           ax + V(0, -1 if da > 0 else 1, 0)))
    cutter = pieces[0]
    for pc in pieces[1:]:
        cutter = cutter.fuse(pc)
    out = body.cut(cutter.clean()).clean()
    FRONT_R_APPLIED[0] = r if out.isValid() else 0.0
    return out if out.isValid() else body


FRONT_R_APPLIED = [None]


PAD_W = 2 * (C.X_SLOT - 4.0)
PAD_Z = (-C.INST_TOP_CORNER_R, None)   # パッド上端 (ネック角Rより下)


def _pad_h():
    xo, zb, zt = body_extents()
    return -C.INST_TOP_CORNER_R - (zb + 3.0)


def make_pad():
    """背板パッド (平置き, Z = 0..PAD_T)"""
    return cq.Solid.makeBox(PAD_W, _pad_h(), C.PAD_T)


def pad_in_use():
    h = _pad_h()
    return cq.Solid.makeBox(PAD_W, C.PAD_T, h, V(-PAD_W / 2.0, -C.PAD_T, -C.INST_TOP_CORNER_R - h))


# -----------------------------------------------------------------------------
def build(export=True):
    body = make_body()
    cam = make_cam_local()
    if export:
        export_stl(to_print_pose(body, PRINT_ROT), "clamp_body.stl")
        # 前面だけに面取りがあるので左右は鏡像の別部品。名前は「正面 (手前) から見た左右」
        # (+X 側のカムは、手前から見ると左)
        export_stl(to_print_pose(cam, PRINT_ROT), "clamp_cam_left.stl")
        export_stl(to_print_pose(cam.mirror("YZ"), PRINT_ROT), "clamp_cam_right.stl")
        export_stl(to_print_pose(make_pad(), []), "clamp_pad_tpu.stl")
    return body, cam


if __name__ == "__main__":
    b, c = build()
    for n, s in (("body", b), ("cam", c)):
        bb = s.BoundingBox()
        print(n, f"{bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}", f"{s.Volume() / 1000:.1f} cm3", s.isValid())
    print("cavity", [round(v, 1) for v in cavity_bounds()], "extents", [round(v, 1) for v in body_extents()])
