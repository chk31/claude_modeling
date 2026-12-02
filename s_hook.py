"""
パーツ1: S字フック (汎用, 2本使用)

平面内 (u, v) で中心線を作り、角を丸めた長方形断面をスイープする。
  上フック : ∩ 形。ルミナス棚板ワイヤー (φRACK_WIRE_D) に掛かる。内径 = ワイヤー径 + 1.5
  胴部     : 上フックの右側から鉛直に下り、クランク(HOOK_JOG_DEG)で左へ寄って下フックへ
             → 上下フックの中心が同じ鉛直線上に並び、荷重線 (u=0) に対して傾かない
  下フック : ∪ 形。固定具の吊り穴(φHANG_HOLE_D)を通り、吊りリブのブリッジを抱える
  返し     : 上下の先端内側に小さな突起 (開口を相手寸法 + HOOK_OPENING_CLEAR まで絞る)
印刷: 平置き (Z = 断面厚み方向)。荷重はすべて積層面内。
"""
import math

import cadquery as cq

import config as C
from cqutil import export_stl, rounded_polygon_wire

W = C.HOOK_SECTION_W
T = C.HOOK_SECTION_T
RU = C.HOOK_TOP_ID / 2.0 + W / 2.0          # 上フック中心線半径
RL = C.HOOK_BOTTOM_ID / 2.0 + W / 2.0       # 下フック中心線半径
H = C.HOOK_LENGTH - RU - RL - W             # 上下フック中心間距離
BETA = math.radians(C.HOOK_JOG_DEG)
RJ = C.HOOK_JOG_R
LS = (RU + RL - 2 * RJ * (1 - math.cos(BETA))) / math.sin(BETA)
REM = H - 2 * RJ * math.sin(BETA) - LS * math.cos(BETA)
S1 = REM / 2.0          # 上フック直下の鉛直部
S2 = REM - S1           # 下フック直上の鉛直部


def checks():
    msgs = []
    ok = True

    def chk(cond, msg):
        nonlocal ok
        ok &= bool(cond)
        msgs.append(("OK " if cond else "NG ") + msg)

    chk(LS > 0, f"胴部クランク直線長 {LS:.1f} > 0")
    chk(S1 >= C.HOOK_TOP_TIP_LEN + 1.0, f"上の鉛直部 {S1:.1f} >= 上先端長+1 ({C.HOOK_TOP_TIP_LEN + 1:.1f}) (開口が狭まらない)")
    chk(S2 >= C.HOOK_BOTTOM_TIP_LEN + 1.0, f"下の鉛直部 {S2:.1f} >= 下先端長+1 ({C.HOOK_BOTTOM_TIP_LEN + 1:.1f})")
    chk(RJ - W / 2.0 >= C.MIN_FILLET, f"クランク内側R {RJ - W / 2:.1f} >= {C.MIN_FILLET}")
    chk(C.HOOK_TOP_ID / 2.0 >= C.MIN_FILLET, f"上フック内側R {C.HOOK_TOP_ID / 2:.2f} >= {C.MIN_FILLET}")
    op_top = C.HOOK_TOP_ID - C.HOOK_TOP_BARB_H
    op_bot = C.HOOK_BOTTOM_ID - C.HOOK_BOTTOM_BARB_H
    chk(op_top >= C.RACK_WIRE_D + C.HOOK_OPENING_CLEAR - 1e-9,
        f"上の開口 {op_top:.2f} >= ワイヤー {C.RACK_WIRE_D} + {C.HOOK_OPENING_CLEAR}")
    chk(op_bot >= C.HANGER_T + C.HOOK_OPENING_CLEAR,
        f"下の開口 {op_bot:.2f} >= 吊りリブ厚 {C.HANGER_T} + {C.HOOK_OPENING_CLEAR}")
    d_sec = enclosing_diameter(section_points(barb=0.0))
    d_tip = enclosing_diameter(section_points(barb=C.HOOK_BOTTOM_BARB_H))
    lim = C.HANG_HOLE_D - C.HOOK_HOLE_PASS_CLEAR
    chk(d_sec <= lim, f"断面の外接円 φ{d_sec:.2f} <= 吊り穴 φ{C.HANG_HOLE_D} - {C.HOOK_HOLE_PASS_CLEAR}")
    chk(d_tip <= lim, f"下先端(返し込み)の外接円 φ{d_tip:.2f} <= φ{lim:.2f} (吊り穴を通せる)")
    # 強度
    sig = bending_stress()
    chk(sig <= C.PLA_ALLOW_STRESS, f"曲げ応力 {sig:.1f} MPa (安全率 {C.HOOK_SAFETY_LOAD_FACTOR} 込み) <= {C.PLA_ALLOW_STRESS} MPa")
    return ok, msgs


def bending_stress(clamp_mass_g=90.0):
    """1本あたり荷重 x 安全率, モーメント腕 = 中心線の荷重線からの最大距離, 曲がりばり係数 1.3"""
    f = (C.INST_MASS_G + clamp_mass_g) / 2.0 * 9.81e-3 * C.HOOK_SAFETY_LOAD_FACTOR
    arm = max(RU, RL, RU - RJ * (1 - math.cos(BETA)))
    z = T * W * W / 6.0
    return 1.3 * f * arm / z


def section_points(barb=0.0, n=8):
    """断面外形の点列 (a: 平面内方向, b: 厚み方向)。barb>0 なら +a 側に返しを足す"""
    r, c = C.HOOK_SECTION_R, C.HOOK_SECTION_CHAMFER
    a1 = W / 2.0 + barb
    pts = [(-W / 2 + c, 0), (a1 - c, 0), (a1, c), (a1, T - r)]
    for i in range(1, n):
        th = math.pi / 2 * i / n
        pts.append((a1 - r + r * math.cos(th), T - r + r * math.sin(th)))
    pts += [(a1 - r, T), (-W / 2 + r, T)]
    for i in range(1, n):
        th = math.pi / 2 + math.pi / 2 * i / n
        pts.append((-W / 2 + r + r * math.cos(th), T - r + r * math.sin(th)))
    pts += [(-W / 2, T - r), (-W / 2, c)]
    return pts


def enclosing_diameter(pts):
    """最小外接円の直径 (小さな点群なので総当たり)"""
    import itertools
    best = 1e9

    def cover(cx, cy, rr):
        return all(math.hypot(px - cx, py - cy) <= rr + 1e-9 for px, py in pts)

    for p, q in itertools.combinations(pts, 2):
        cx, cy = (p[0] + q[0]) / 2, (p[1] + q[1]) / 2
        rr = math.hypot(p[0] - q[0], p[1] - q[1]) / 2
        if rr * 2 < best and cover(cx, cy, rr):
            best = rr * 2
    for p, q, s in itertools.combinations(pts, 3):
        ax, ay = p
        bx, by = q
        cx_, cy_ = s
        d = 2 * (ax * (by - cy_) + bx * (cy_ - ay) + cx_ * (ay - by))
        if abs(d) < 1e-12:
            continue
        ux = ((ax ** 2 + ay ** 2) * (by - cy_) + (bx ** 2 + by ** 2) * (cy_ - ay) + (cx_ ** 2 + cy_ ** 2) * (ay - by)) / d
        uy = ((ax ** 2 + ay ** 2) * (cx_ - bx) + (bx ** 2 + by ** 2) * (ax - cx_) + (cx_ ** 2 + cy_ ** 2) * (bx - ax)) / d
        rr = math.hypot(ax - ux, ay - uy)
        if rr * 2 < best and cover(ux, uy, rr):
            best = rr * 2
    return best


def centerline_edges():
    V = cq.Vector
    e = []
    tu, tl = C.HOOK_TOP_TIP_LEN, C.HOOK_BOTTOM_TIP_LEN
    # 上フック
    e.append(cq.Edge.makeLine(V(-RU, -tu, 0), V(-RU, 0, 0)))
    e.append(cq.Edge.makeThreePointArc(V(-RU, 0, 0), V(0, RU, 0), V(RU, 0, 0)))
    e.append(cq.Edge.makeLine(V(RU, 0, 0), V(RU, -S1, 0)))
    # クランク
    c1 = (RU - RJ, -S1)
    p2 = (c1[0] + RJ * math.cos(BETA), c1[1] - RJ * math.sin(BETA))
    m1 = (c1[0] + RJ * math.cos(BETA / 2), c1[1] - RJ * math.sin(BETA / 2))
    e.append(cq.Edge.makeThreePointArc(V(RU, -S1, 0), V(*m1, 0), V(*p2, 0)))
    p3 = (p2[0] - LS * math.sin(BETA), p2[1] - LS * math.cos(BETA))
    e.append(cq.Edge.makeLine(V(*p2, 0), V(*p3, 0)))
    c2 = (p3[0] + RJ * math.cos(BETA), p3[1] - RJ * math.sin(BETA))
    p4 = (c2[0] - RJ, c2[1])
    m2 = (c2[0] - RJ * math.cos(BETA / 2), c2[1] + RJ * math.sin(BETA / 2))
    e.append(cq.Edge.makeThreePointArc(V(*p3, 0), V(*m2, 0), V(*p4, 0)))
    assert abs(p4[0] + RL) < 1e-6, p4
    e.append(cq.Edge.makeLine(V(*p4, 0), V(-RL, -H, 0)))
    # 下フック
    e.append(cq.Edge.makeThreePointArc(V(-RL, -H, 0), V(0, -H - RL, 0), V(RL, -H, 0)))
    e.append(cq.Edge.makeLine(V(RL, -H, 0), V(RL, -H + tl, 0)))
    return e


def _barb(u_face, v0, v1, direction, h, entry_at_low):
    """先端内側の返し。direction=+1 で +u へ突出。差し込み側を 45° の斜面に"""
    u1 = u_face + direction * h
    if entry_at_low:
        pts = [(u_face, v0), (u1, v0 + h), (u1, v1), (u_face, v1)]
    else:
        pts = [(u_face, v0), (u1, v0), (u1, v1 - h), (u_face, v1)]
    pts = [(u_face - direction * 0.5, p[1]) if abs(p[0] - u_face) < 1e-9 else p for p in pts]
    wire = rounded_polygon_wire(pts, [0, 0.4, 0.4, 0], plane="XY")
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(0, 0, T))


def make_hook():
    path = cq.Wire.assembleEdges(centerline_edges())
    # 断面: 始点 (-RU, -tip) で進行方向 +v に垂直な面 (X-Z) に置く
    sp = section_points()
    x0, y0 = -RU, -C.HOOK_TOP_TIP_LEN
    sec_edges = []
    n = len(sp)
    for i in range(n):
        a, b = sp[i], sp[(i + 1) % n]
        sec_edges.append(cq.Edge.makeLine(cq.Vector(x0 + a[0], y0, a[1]), cq.Vector(x0 + b[0], y0, b[1])))
    sec = cq.Wire.assembleEdges(sec_edges)
    hook = cq.Solid.sweep(sec, [], path, makeSolid=True, isFrenet=False)
    # 返し
    tu, tl = C.HOOK_TOP_TIP_LEN, C.HOOK_BOTTOM_TIP_LEN
    b_top = _barb(-RU + W / 2.0, -tu, -tu + C.HOOK_BARB_L, +1, C.HOOK_TOP_BARB_H, entry_at_low=True)
    b_bot = _barb(RL - W / 2.0, -H + tl - C.HOOK_BARB_L, -H + tl, -1, C.HOOK_BOTTOM_BARB_H, entry_at_low=False)
    hook = hook.fuse(b_top).fuse(b_bot).clean()
    return hook


def hook_in_use(x_center, top_wire_center):
    """使用姿勢: フック平面 = YZ, 厚み = X。上フック内側頂部がワイヤー上面に乗る位置"""
    h = make_hook()
    # (x,y,z) -> (z, x, y) : (1,1,1) 軸まわり 120°
    h = h.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 1, 1), 120)
    yw, zw = top_wire_center
    dz = C.HOOK_TOP_ID / 2.0 - C.RACK_WIRE_D / 2.0
    return h.translate(cq.Vector(x_center - T / 2.0, yw, zw - dz))


def lower_inner_bottom_from_wire():
    """ワイヤー中心 → 下フック内側底 の鉛直距離"""
    dz = C.HOOK_TOP_ID / 2.0 - C.RACK_WIRE_D / 2.0
    return dz + H + C.HOOK_BOTTOM_ID / 2.0


def build(export=True):
    hook = make_hook()
    if export:
        export_stl(hook, "s_hook.stl")
    return hook


if __name__ == "__main__":
    ok, msgs = checks()
    print("\n".join(msgs))
    h = build()
    bb = h.BoundingBox()
    print(f"bbox {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}  vol {h.Volume()/1000:.2f} cm3  valid {h.isValid()}")
    print(f"H={H:.2f} LS={LS:.2f} S1={S1:.2f} S2={S2:.2f}")
