"""
組付けプレビューと干渉・寸法チェック

ラック(棚板ワイヤー) → S字フック×2 → 固定具 (カムクリート) → インスタコード(簡易ダミー)
出力:
  png/assembly_overview.png   全体 (等角/正面/側面)
  png/assembly_closeup.png    固定具まわり拡大 + カム断面 (ネック幅 58/60/62)
  docs/check_report.md        干渉体積・寸法矛盾のチェック結果
"""
import math
import os

import cadquery as cq
import matplotlib.pyplot as plt

import clamp as K
import config as C
import render as R
import s_hook as S
from cqutil import DOC_DIR, PNG_DIR, inter_volume, to_print_pose

V = cq.Vector
COL = {
    "rack": (0.55, 0.55, 0.6), "hook": (0.95, 0.75, 0.2), "body": (0.45, 0.65, 0.95),
    "cam": (0.95, 0.45, 0.4), "bolt": (0.35, 0.35, 0.38), "pad": (0.85, 0.3, 0.85),
    "inst": (0.85, 0.85, 0.82), "button": (0.3, 0.3, 0.35),
}
CONTACT_TOL = 1.0   # mm3 以下は「接触」とみなす (テッセレーション誤差・接触面)
_CAM = {}


def cam_local():
    if "c" not in _CAM:
        _CAM["c"] = K.make_cam_local()
    return _CAM["c"]


def instacode_dummy(w=C.INST_TOP_W, t=C.INST_T_NOM, top=C.NECK_TOP_Z):
    """簡易ダミー: ネック(幅 w, 上端角R) + 胴体(幅 INST_W)。厚み t, 背面 Y=0, 上端 Z=top"""
    r = C.INST_TOP_CORNER_R
    neck = (cq.Workplane("XZ").center(0, -C.INST_NECK_LEN / 2.0)
            .rect(w, C.INST_NECK_LEN).extrude(-t)
            .edges("|Y and >Z").fillet(r).val())
    bw, bl = C.INST_W, C.INST_L - C.INST_NECK_LEN + 20
    bod = (cq.Workplane("XZ").center(0, -C.INST_L + bl / 2.0).rect(bw, bl).extrude(-t)
           .edges("|Y").fillet(30).val())
    inst = neck.fuse(bod).clean().translate(V(0, 0, top))
    btns = None
    for i in range(4):
        x = -w / 2.0 + 10 + i * (w - 20) / 3.0
        b = cq.Solid.makeCylinder(4.0, C.INST_BUTTON_PROTRUDE, V(x, t, top - C.INST_BUTTON_DIST - 4.0), V(0, 1, 0))
        btns = b if btns is None else btns.fuse(b)
    return inst, btns


def bolts():
    """カム軸ボルト (M4×L) + ナット類の簡易形状"""
    out = []
    y_head = C.Y_BACK_OUT + C.PIVOT_HEAD_H + 0.2
    for s in (1, -1):
        x = s * C.PIVOT_X
        b = cq.Solid.makeCylinder(C.PIVOT_D / 2.0, C.PIVOT_LEN, V(x, y_head, C.PIVOT_Z), V(0, 1, 0))
        b = b.fuse(cq.Solid.makeCylinder(C.PIVOT_HEAD_D / 2.0, C.PIVOT_HEAD_H, V(x, y_head - C.PIVOT_HEAD_H, C.PIVOT_Z),
                                         V(0, 1, 0)))
        b = b.fuse(cq.Solid.makeCylinder(3.9, C.PIVOT_NUT_H, V(x, C.Y_BACK_IN, C.PIVOT_Z), V(0, 1, 0)))
        b = b.fuse(cq.Solid.makeCylinder(3.9, C.PIVOT_NYLOC_H, V(x, C.CAM_Y1 + C.PIVOT_WASHER_T, C.PIVOT_Z), V(0, 1, 0)))
        out.append(b)
    return out


def seat_hooks(body):
    """吊り穴上のブリッジが下フック内側に乗る位置 (干渉しない最も高い位置) を二分法で探す"""
    hole_top = C.HANGER_HOLE_Z + C.HANGER_HOLE_R
    x = C.HANG_HOLE_XS[0]
    lo, hi = -2.0, 1.0
    for _ in range(14):
        mid = (lo + hi) / 2.0
        zw = hole_top + mid + S.lower_inner_bottom_from_wire()
        if inter_volume(S.hook_in_use(x, (C.HANGER_Y, zw)), body) > 0.01:
            hi = mid
        else:
            lo = mid
    return lo, hole_top + lo + S.lower_inner_bottom_from_wire()


def scene(w=C.INST_TOP_W, t=C.INST_T_NOM, with_rack=True, with_inst=True, body=None, delta=None):
    body = K.make_body() if body is None else body
    d = C.cam_delta(w) if delta is None else delta
    items = {"body": body, "cam0": K.cam_in_use(d, +1, cam_local()), "cam1": K.cam_in_use(d, -1, cam_local()),
             "pad": K.pad_in_use()}
    for i, b in enumerate(bolts()):
        items[f"bolt{i}"] = b
    seat, zw = seat_hooks(body)
    for i, x in enumerate(C.HANG_HOLE_XS):
        items[f"hook{i}"] = S.hook_in_use(x, (C.HANGER_Y, zw))
    if with_rack:
        items["rack"] = cq.Solid.makeCylinder(C.RACK_WIRE_D / 2.0, 200, V(-100, C.HANGER_Y, zw), V(1, 0, 0))
    if with_inst:
        inst, btn = instacode_dummy(w, t)
        items["inst"], items["button"] = inst, btn
    return items, seat, zw


def colored(items, alpha=None):
    out = []
    for k, v in items.items():
        key = "".join(ch for ch in k if not ch.isdigit())
        op = alpha.get(key, 1.0) if alpha else 1.0
        out.append((v, COL[key], op))
    return out


def section_y(items, y_cut):
    """Y < y_cut の側だけ残す (手前から見た断面)"""
    keep = cq.Solid.makeBox(1000, 1000, 1000, V(-500, -1000 + y_cut, -500))
    out = {}
    for k, v in items.items():
        try:
            s = v.intersect(keep)
            if s.Volume() > 1e-6:
                out[k] = s
        except Exception:
            pass
    return out


# -----------------------------------------------------------------------------
def checks():
    rows = []

    def add(name, ok, detail):
        rows.append((name, ok, detail))

    body = K.make_body()
    cam = cam_local()
    items, seat, zw = scene(body=body)
    hooks = [items["hook0"], items["hook1"]]

    # --- 干渉 (公称)
    inst, btn = items["inst"], items["button"]
    pairs = [("本体 × インスタコード", body, inst), ("本体 × ボタン", body, btn),
             ("ラックワイヤー × S字フック", items["rack"], hooks[0]), ("本体 × S字フック", body, hooks[0]),
             ("S字フック × S字フック", hooks[0], hooks[1]), ("パッド × 本体", items["pad"], body),
             ("パッド × インスタコード", items["pad"], inst), ("ボルト × インスタコード", items["bolt0"], inst),
             ("カム × ボタン", items["cam0"], btn)]
    for name, a, b in pairs:
        v = inter_volume(a, b)
        add("干渉: " + name, v <= CONTACT_TOL, f"{v:.3f} mm3")

    # --- 幅ごとのカム (接触 / 本体と非干渉)
    for w in (C.W_MIN, C.INST_TOP_W, C.W_MAX):
        d = C.cam_delta(w)
        inst_w, _ = instacode_dummy(w)
        for s, nm in ((+1, "右"), (-1, "左")):
            cm = K.cam_in_use(d, s, cam)
            v_i = inter_volume(cm, inst_w)
            v_b = inter_volume(cm, body)
            gap = cm.distance(inst_w)
            add(f"幅{w:.0f}: {nm}カムがネックに接触 (すき間≒0, 食い込みなし) / 本体と非干渉",
                v_i <= CONTACT_TOL and v_b <= CONTACT_TOL and gap <= 0.05,
                f"すき間 {gap:.3f} mm, 食い込み {v_i:.3f} / 本体 {v_b:.3f} mm3")
        add(f"幅{w:.0f}: 本体 × ネック", inter_volume(body, inst_w) <= CONTACT_TOL, f"{inter_volume(body, inst_w):.3f} mm3")
    # 厚み違い
    for t in (C.INST_T_MIN, C.INST_T_MAX):
        it, bt = instacode_dummy(C.INST_TOP_W, t)
        add(f"厚み{t:.0f}: 本体/ボタンと非干渉", inter_volume(body, it) + inter_volume(body, bt) <= CONTACT_TOL,
            f"{inter_volume(body, it) + inter_volume(body, bt):.3f} mm3")

    # --- ストッパー
    for lim, nm, sgn in ((C.DELTA_REST, "閉じ側(待機)", +1), (C.DELTA_OPEN, "開き側", -1)):
        v_at = inter_volume(K.cam_in_use(lim, +1, cam), body)
        v_over = inter_volume(K.cam_in_use(lim + sgn * math.radians(3.0), +1, cam), body)
        add(f"ストッパー {nm}: 限界角で非干渉 / 3° 越えで当たる", v_at <= CONTACT_TOL and v_over > CONTACT_TOL,
            f"{math.degrees(lim):+.1f}°: {v_at:.2f} / +3°: {v_over:.2f} mm3")

    # --- 差し込み
    reach = C.W_LO / 2.0
    add("待機カムが最小幅ネックに届く (幅/2 > カム内端)", C.W_MIN / 2.0 > reach, f"カム内端 x={reach:.1f} / 最小幅/2 {C.W_MIN / 2:.1f}")
    ov = C.W_MAX / 2.0 - reach
    add("差し込み時のカムとの重なり <= 前面ガイド面取り", ov <= C.CAM_LEADIN, f"{ov:.1f} <= {C.CAM_LEADIN:.1f}")
    add("差し込み口 >= 最大幅 + すき間", 2 * C.X_SLOT >= C.W_MAX + 2 * C.SLOT_CLEAR - 1e-9, f"{2 * C.X_SLOT:.1f}")
    for w in (C.W_MIN, C.W_MAX):
        xc, zc = C.contact_point(w)
        depth = C.NECK_TOP_Z - zc
        add(f"幅{w:.0f}: 接触点がネック角R({C.INST_TOP_CORNER_R:.0f}) + 3 より下", depth >= C.INST_TOP_CORNER_R + 3,
            f"深さ {depth:.1f}")
    add("カムの接触範囲 (Y) がネック側面の平らな部分にある",
        C.CAM_Y0 >= C.INST_EDGE_R and C.CAM_Y1 <= C.INST_T_MIN - C.INST_EDGE_R,
        f"Y {C.CAM_Y0:.1f}〜{C.CAM_Y1:.1f} / 平坦部 {C.INST_EDGE_R:.0f}〜{C.INST_T_MIN - C.INST_EDGE_R:.0f}")
    xo, zb, zt = K.body_extents()
    add("固定具の下端がボタン列より上", C.NECK_TOP_Z - zb <= C.INST_BUTTON_DIST,
        f"下端 深さ {C.NECK_TOP_Z - zb:.1f} / ボタン列 {C.INST_BUTTON_DIST:.0f} (ボタンは前面中央なので本体とは非干渉)")

    # --- ロックの成立
    sf = C.MU_CAM / C.TAN_PSI
    add(f"自己ロック: μ({C.MU_CAM}) / tanψ >= {C.LOCK_SF}", sf >= C.LOCK_SF, f"{sf:.2f}")
    for d, nm in ((C.DELTA_OPEN, "開き"), (C.cam_delta(C.INST_TOP_W), "公称"), (C.DELTA_REST, "待機")):
        com = K.cam_in_use(d, +1, cam).Center()
        add(f"カムの自重が閉じる向きに働く ({nm}): 重心が軸より内側", com.x < C.PIVOT_X - 0.5,
            f"重心 x={com.x:.1f} / 軸 x={C.PIVOT_X:.1f}")

    # --- ボルト
    y_head = C.Y_BACK_OUT + C.PIVOT_HEAD_H + 0.2
    y_end = y_head + C.PIVOT_LEN
    need = C.CAM_Y1 + C.PIVOT_WASHER_T + C.PIVOT_NYLOC_H - 0.5
    add(f"M{C.PIVOT_D:.0f}×{C.PIVOT_LEN:.0f}: ナイロンナットに掛かり、前面から出ない", need <= y_end <= C.FRONT_Y,
        f"先端 Y={y_end:.1f} (必要 {need:.1f}, 前面 {C.FRONT_Y:.1f})")
    m = C.INST_WEIGHT_N / (2 * C.TAN_PSI) * (C.CAM_Y0 + C.CAM_T / 2 - C.Y_BACK_IN)
    sig = m / (math.pi * (C.PIVOT_D * 0.8) ** 3 / 32)
    add("片持ちボルトの曲げ応力 (谷径) < 150 MPa", sig < 150, f"{sig:.0f} MPa")
    add(f"ザグリ下の背板 >= {C.MIN_WALL}", C.BACK_T - C.PIVOT_HEAD_H - 0.2 >= C.MIN_WALL,
        f"{C.BACK_T - C.PIVOT_HEAD_H - 0.2:.1f}")

    # --- 壁厚 / R
    walls = {"背板": C.BACK_T, "外壁": C.WALL, "カム室の床 (足)": C.FLOOR_T, "吊り穴下の肉": C.HANGER_UNDER,
             "吊り穴上のブリッジ": C.HANGER_BRIDGE, "吊り穴まわりのウェブ": C.HANGER_T,
             "フックポケットの床": C.HOOK_POCKET_FLOOR, "カムのボス": C.CAM_HUB_R - C.PIVOT_BORE_D / 2,
             "S字フック断面": min(C.HOOK_SECTION_W, C.HOOK_SECTION_T)}
    for k, v in walls.items():
        add(f"壁厚 >= {C.MIN_WALL}: {k}", v >= C.MIN_WALL, f"{v:.2f}")
    add(f"角R >= R{C.MIN_FILLET} (正面形状の全角)",
        min(C.BODY_CORNER_R, C.OPENING_CORNER_R, C.SLOT_MOUTH_R, C.CAM_EDGE_R) >= C.MIN_FILLET,
        f"外形 R{C.BODY_CORNER_R:.0f} / 開口 R{C.OPENING_CORNER_R:.0f} / 差し込み口 R{C.SLOT_MOUTH_R:.0f} / カム R{C.CAM_EDGE_R:.0f}")

    # --- S字フック
    ok, msgs = S.checks()
    for msg in msgs:
        add("S字フック: " + msg[3:], msg.startswith("OK"), "")
    add("S字フック: 着座位置 (下フック内側底 − 吊り穴上端)", abs(seat) < 1.0, f"{seat:+.2f} mm")

    # --- 造形範囲
    poses = {"clamp_body": to_print_pose(body, K.PRINT_ROT), "clamp_cam": to_print_pose(cam, K.PRINT_ROT),
             "s_hook": S.make_hook()}
    for k, v in poses.items():
        b = v.BoundingBox()
        fits = b.xlen <= C.BUILD_VOLUME[0] and b.ylen <= C.BUILD_VOLUME[1] and b.zlen <= C.BUILD_VOLUME[2]
        add(f"造形範囲 {C.BUILD_VOLUME[0]:.0f}³ に収まる: {k}", fits, f"{b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f}")

    # --- 重量と傾き
    m_body = body.Volume() / 1000 * C.PLA_DENSITY * C.PRINT_FILL_RATIO
    m_cam = cam.Volume() / 1000 * C.CAM_DENSITY * 0.8
    m_hw = 2 * 6.0
    m_clamp = m_body + 2 * m_cam + m_hw
    m_hook = S.make_hook().Volume() / 1000 * C.PLA_DENSITY
    com_c = cq.Compound.makeCompound([body, items["cam0"], items["cam1"]]).Center()
    com_i = inst.Center()
    y_com = (com_c.y * m_clamp + com_i.y * C.INST_MASS_G) / (m_clamp + C.INST_MASS_G)
    z_com = (com_c.z * m_clamp + com_i.z * C.INST_MASS_G) / (m_clamp + C.INST_MASS_G)
    tilt = math.degrees(math.atan2(C.HANGER_Y - y_com, C.HANGER_HOLE_Z - z_com))
    add("吊り下げ時の傾き (+ = ネック上端が背板側へ寄りかかる)", 0 <= tilt < 2.0,
        f"{tilt:+.2f}° (重心 Y={y_com:.1f}, 吊り点 Y={C.HANGER_Y:.1f})")
    add("重量見積り", True, f"本体 約{m_body:.0f} g + カム 約{m_cam:.0f} g ×2 + 金物 約{m_hw:.0f} g / S字フック 約{m_hook:.1f} g/本")
    add("全長 (ワイヤー中心 → インスタコード下端)", True, f"{zw - (C.NECK_TOP_Z - C.INST_L):.0f} mm")
    return rows


def write_report(rows):
    ng = [r for r in rows if not r[1]]
    md = "# 組付けチェック結果\n\n自動生成: `python assembly.py`\n\n"
    md += f"**{len(rows) - len(ng)} / {len(rows)} 項目 OK**" + ("" if not ng else f"  (NG {len(ng)} 件)") + "\n\n"
    md += f"干渉体積が {CONTACT_TOL} mm³ 以下は接触 (面で触れているだけ) とみなす。\n\n"
    md += "| 項目 | 判定 | 値 |\n|---|---|---|\n"
    for n, ok, d in rows:
        md += f"| {n} | {'OK' if ok else '**NG**'} | {d} |\n"
    with open(os.path.join(DOC_DIR, "check_report.md"), "w") as f:
        f.write(md)
    return ng


def previews():
    body = K.make_body()
    items, _, zw = scene(body=body)
    ov = colored(items)
    fig, axes = plt.subplots(1, 3, figsize=(18, 9))
    for ax, v in zip(axes, ["iso", "front", "side"]):
        ax.imshow(R.render(ov, v, size=(800, 1000)))
        ax.set_title(R.VIEW_LABEL[v])
        ax.axis("off")
    fig.suptitle("組付け: ラック棚板ワイヤー → S字フック×2 → 固定具 (カムクリート式) → インスタコード (簡易ダミー)",
                 fontsize=14)
    fig.tight_layout()
    fig.savefig(os.path.join(PNG_DIR, "assembly_overview.png"), dpi=100)
    plt.close(fig)

    clip = cq.Solid.makeBox(300, 300, 130, V(-150, -150, -100))
    near = dict(items)
    near["inst"] = items["inst"].intersect(clip)
    fig, axes = plt.subplots(2, 3, figsize=(18, 11.5))
    axes = axes.ravel()
    axes[0].imshow(R.render(colored(near), "iso", size=(800, 700)))
    axes[0].set_title("固定具まわり (等角)")
    axes[1].imshow(R.render(colored(near, {"inst": 0.35, "button": 0.35}), "iso2", size=(800, 700)))
    axes[1].set_title("反対側から (インスタコード半透明)")
    noinst = {k: v for k, v in near.items() if k not in ("inst", "button", "rack")}
    axes[2].imshow(R.render(colored(noinst), "back", size=(800, 700)))
    axes[2].set_title("背面 (印刷時のベッド面, ボルト頭はザグリ内)")
    xo, zb, zt = K.body_extents()
    bnds = (-xo - 3, xo + 3, -10, 40, zb - 25, zt + 3)
    ycut = C.CAM_Y0 + C.CAM_T / 2.0
    for ax, w in zip(axes[3:], (C.W_MIN, C.INST_TOP_W, C.W_MAX)):
        it, _, _ = scene(w=w, body=body, with_rack=False)
        it = {k: v for k, v in it.items() if not k.startswith("hook")}
        it["inst"] = it["inst"].intersect(clip)
        sec = section_y(it, ycut)
        ax.imshow(R.render(colored(sec), "front", size=(800, 560), bounds=bnds))
        xc, zc = C.contact_point(w)
        ax.set_title(f"Y={ycut:.0f} 断面  ネック幅 {w:.0f}: カム回転 {math.degrees(C.cam_delta(w)):.0f}°, "
                     f"接触深さ {C.NECK_TOP_Z - zc:.1f}")
    for ax in axes:
        ax.axis("off")
    fig.suptitle(f"固定具 拡大 / カム断面 (ψ={C.CAM_PSI_DEG:.0f}°, カム {C.CAM_MATERIAL})", fontsize=14)
    fig.tight_layout()
    fig.savefig(os.path.join(PNG_DIR, "assembly_closeup.png"), dpi=100)
    plt.close(fig)


def insertion_preview():
    """差し込み手順の連続図 (上から見た図 + 正面断面)"""
    body = K.make_body()
    cam = cam_local()
    xo, zb, zt = K.body_extents()
    steps = [("1. 天井に当てて手前から押し込む", 40.0, C.DELTA_REST, 0.0),
             ("2. ネックの角がカムの面取りを押し、カムが開く", 18.0, C.cam_delta(C.INST_TOP_W) - math.radians(12), 0.0),
             ("3. 背板に当たるまで押し込む", 0.0, C.cam_delta(C.INST_TOP_W) - math.radians(4), 0.0),
             ("4. 手を離す → 少し下がってカムが閉じロック", 0.0, C.cam_delta(C.INST_TOP_W), C.NECK_TOP_Z)]
    fig, axes = plt.subplots(2, 4, figsize=(20, 9.5))
    yc = C.CAM_Y0 + C.CAM_T / 2.0
    for i, (title, dy, d, top) in enumerate(steps):
        inst, btn = instacode_dummy(C.INST_TOP_W, C.INST_T_NOM, top)
        inst = inst.translate(V(0, dy, 0))
        clip = cq.Solid.makeBox(300, 300, 110, V(-150, -150, -100))
        it = {"body": body, "cam0": K.cam_in_use(d, 1, cam), "cam1": K.cam_in_use(d, -1, cam),
              "inst": inst.intersect(clip)}
        # 上から: カムの高さで水平断面
        zcut = C.contact_point(C.INST_TOP_W)[1] + 2
        keep = cq.Solid.makeBox(400, 400, 400, V(-200, -200, zcut - 400))
        top_sec = {k: v.intersect(keep) for k, v in it.items()}
        axes[0, i].imshow(R.render(colored(top_sec), "top", size=(700, 420),
                                   bounds=(-xo - 3, xo + 3, -12, 80, -60, 20)))
        axes[0, i].set_title(title, fontsize=11)
        sec = section_y(it, yc)
        axes[1, i].imshow(R.render(colored(sec, {"inst": 0.6}), "front", size=(700, 420),
                                   bounds=(-xo - 3, xo + 3, -10, 40, zb - 20, zt + 3)))
    for ax in axes.ravel():
        ax.axis("off")
    axes[0, 0].text(-0.02, 0.5, f"上から\n(Z={zcut:.0f} 断面)", transform=axes[0, 0].transAxes, ha="right", va="center")
    axes[1, 0].text(-0.02, 0.5, f"正面\n(Y={yc:.0f} 断面)", transform=axes[1, 0].transAxes, ha="right", va="center")
    fig.suptitle("取り付け手順 (外すときは逆: 少し持ち上げる → 手前に引く)", fontsize=14)
    fig.tight_layout()
    fig.savefig(os.path.join(PNG_DIR, "insertion_steps.png"), dpi=100)
    plt.close(fig)


if __name__ == "__main__":
    rows = checks()
    ng = write_report(rows)
    for n, ok, d in rows:
        print("OK " if ok else "NG ", n, d)
    previews()
    insertion_preview()
    print("NG:", len(ng))
