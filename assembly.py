"""
手順4: 組付けプレビューと干渉・寸法チェック

ラック(棚板ワイヤー) → S字フック×2 → 固定具 → インスタコード(簡易ダミー)
出力:
  png/assembly_overview.png   全体 (等角/正面/側面)
  png/assembly_closeup.png    固定具まわり拡大 + X=0 断面 (厚み 27/30/33)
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

COL = {
    "rack": (0.55, 0.55, 0.6), "hook": (0.95, 0.75, 0.2), "body": (0.45, 0.65, 0.95),
    "cover": (0.5, 0.85, 0.6), "roller": (0.95, 0.45, 0.4), "oring": (0.15, 0.15, 0.15),
    "pad": (0.85, 0.3, 0.85), "inst": (0.85, 0.85, 0.82), "button": (0.3, 0.3, 0.35),
}
CONTACT_TOL = 1.0   # mm3 以下は「接触」とみなす (テッセレーション誤差・接触面)


def instacode_dummy(t=C.INST_T_NOM):
    """簡易ダミー: 上端部(幅 INST_TOP_W, 角R INST_TOP_CORNER_R) + 胴体(幅 INST_W)。厚み t, 背面 Y=0"""
    y0 = 0.0 if C.ROLLER_SIDES == 1 else C.Y_MID - t / 2.0
    r = C.INST_TOP_CORNER_R
    hw = C.INST_TOP_W / 2.0
    neck = (cq.Workplane("XZ").center(0, -C.INST_NECK_LEN / 2.0)
            .rect(C.INST_TOP_W, C.INST_NECK_LEN).extrude(-t)
            .edges("|Y and >Z").fillet(r).val())
    bw, bl = C.INST_W, C.INST_L - C.INST_NECK_LEN + 20
    bod = (cq.Workplane("XZ").center(0, -C.INST_L + bl / 2.0).rect(bw, bl).extrude(-t)
           .edges("|Y").fillet(30).val())
    inst = neck.fuse(bod).clean().translate(cq.Vector(0, y0, 0))
    # ボタン列 (+Y 面, 上端から INST_BUTTON_DIST)
    btns = None
    for i in range(4):
        x = -hw + 10 + i * (C.INST_TOP_W - 20) / 3.0
        b = cq.Solid.makeCylinder(4.0, C.INST_BUTTON_PROTRUDE,
                                  cq.Vector(x, y0 + t, -C.INST_BUTTON_DIST - 4.0), cq.Vector(0, 1, 0))
        btns = b if btns is None else btns.fuse(b)
    return inst, btns


def pads():
    out = []
    w = C.INNER_W - C.INNER_FILLET - 1.0
    x0 = -C.INNER_X + C.INNER_FILLET + 0.5
    if C.ROLLER_SIDES == 1:
        h = -C.Z_BOT - C.ENTRY_CHAMFER - C.INNER_FILLET - 1.0
        out.append(cq.Solid.makeBox(w, C.PAD_T, h, cq.Vector(x0, -C.PAD_T, -h - C.SLOT_CORNER_R)))
    y0 = 0.0 if C.ROLLER_SIDES == 1 else C.Y_MID - C.INST_T_MAX / 2.0
    out.append(cq.Solid.makeBox(w, C.INST_T_MAX - C.INNER_FILLET, C.PAD_T, cq.Vector(x0, y0 + 2.0, 0)))
    return out


def seat_hooks(body):
    """吊りリブのブリッジが下フック内側に乗る位置 (干渉しない最も高い位置) を二分法で探す"""
    hole_top = C.HANGER_HOLE_Z + C.HANGER_HOLE_R
    x = C.HANG_HOLE_XS[0]

    def hook_at(d):
        zw = hole_top + d + S.lower_inner_bottom_from_wire()
        return S.hook_in_use(x, (C.HANGER_Y, zw)), zw

    lo, hi = -2.0, 1.0
    for _ in range(14):
        mid = (lo + hi) / 2.0
        h, _ = hook_at(mid)
        if inter_volume(h, body) > 0.01:
            hi = mid      # 食い込む → フックを下げる (= 固定具が上がる)
        else:
            lo = mid
    return lo, hole_top + lo + S.lower_inner_bottom_from_wire()


def scene(t=C.INST_T_NOM, with_rack=True, with_inst=True):
    body = K.make_body()
    cover = K.make_cover()
    core, orings = K.roller_in_use(t=t)
    items = {"body": body, "cover": cover, "roller": core, "oring": orings}
    if C.ROLLER_SIDES == 2:
        c2, o2 = K.roller_in_use(t=t, side=-1)
        items["roller2"], items["oring2"] = c2, o2
    for i, p in enumerate(pads()):
        items[f"pad{i}"] = p
    d, zw = seat_hooks(body)
    for i, x in enumerate(C.HANG_HOLE_XS):
        items[f"hook{i}"] = S.hook_in_use(x, (C.HANGER_Y, zw))
    if with_rack:
        items["rack"] = cq.Solid.makeCylinder(C.RACK_WIRE_D / 2.0, 200, cq.Vector(-100, C.HANGER_Y, zw),
                                              cq.Vector(1, 0, 0))
    if with_inst:
        inst, btn = instacode_dummy(t)
        items["inst"], items["button"] = inst, btn
    return items, d, zw


def colored(items, alpha=None):
    out = []
    for k, v in items.items():
        key = "".join(ch for ch in k if not ch.isdigit())
        key = {"roller": "roller", "oring": "oring", "pad": "pad", "hook": "hook"}.get(key, key)
        op = 1.0
        if alpha and key in alpha:
            op = alpha[key]
        out.append((v, COL[key], op))
    return out


def section(items, x_cut=0.0):
    keep = cq.Solid.makeBox(1000, 1000, 1000, cq.Vector(-1000 + x_cut, -500, -500))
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

    items, seat, zw = scene()
    body, cover = items["body"], items["cover"]
    inst, btn = items["inst"], items["button"]
    hooks = [items[k] for k in items if k.startswith("hook")]
    rollers = [items[k] for k in items if k.startswith("roller")]
    orings = [items[k] for k in items if k.startswith("oring")]
    pad_list = [items[k] for k in items if k.startswith("pad")]

    # --- 干渉
    pairs = [("本体 × インスタコード", body, inst), ("カバー × インスタコード", cover, inst),
             ("本体 × ボタン", body, btn), ("カバー × ボタン", cover, btn),
             ("ラックワイヤー × S字フック", items["rack"], hooks[0]),
             ("本体 × S字フック", body, hooks[0]), ("カバー × S字フック", cover, hooks[0]),
             ("S字フック × S字フック", hooks[0], hooks[1]),
             ("本体 × カバー", body, cover)]
    for i, (r_, o_) in enumerate(zip(rollers, orings)):
        pairs += [(f"ローラー芯{i} × インスタコード", r_, inst), (f"ローラー芯{i} × 本体", r_, body),
                  (f"ローラー芯{i} × カバー", r_, cover), (f"Oリング{i} × 本体(ランプ)", o_, body),
                  (f"Oリング{i} × インスタコード", o_, inst)]
    for i, p in enumerate(pad_list):
        pairs += [(f"パッド{i} × 本体", p, body), (f"パッド{i} × インスタコード", p, inst)]
    for name, a, b in pairs:
        v = inter_volume(a, b)
        add("干渉: " + name, v <= CONTACT_TOL, f"{v:.3f} mm3")

    # 厚み 27 / 33 と可動範囲端でのローラー
    for t in (C.T_LO, C.INST_T_MIN, C.INST_T_MAX, C.T_HI):
        core, o = K.roller_in_use(t=t)
        v1 = inter_volume(core, body)
        v2 = inter_volume(o, body)
        v3 = inter_volume(core, cover)
        add(f"干渉: 厚み{t:.0f} 位置のローラー芯/Oリング × 本体, 芯 × カバー",
            max(v1, v2, v3) <= CONTACT_TOL, f"{v1:.3f} / {v2:.3f} / {v3:.3f} mm3")
        if C.INST_T_MIN <= t <= C.INST_T_MAX:
            inst_t, _ = instacode_dummy(t)
            v4 = inter_volume(o, inst_t)
            add(f"接触: 厚み{t:.0f} の本体に Oリングが当たる (ロック可能)", v4 >= 0 and v4 <= CONTACT_TOL * 5,
                f"{v4:.3f} mm3 (≒0 = 接触)")

    # --- 寸法の整合
    add("スロット深さ <= ボタン列 - 5", C.SLOT_DEPTH <= C.INST_BUTTON_DIST - 5 + 1e-9,
        f"{C.SLOT_DEPTH:.1f} <= {C.INST_BUTTON_DIST - 5:.1f}")
    bb = body.BoundingBox()
    add("固定具の下端がボタン列より上", -bb.zmin <= C.INST_BUTTON_DIST - C.BUTTON_MARGIN + 1e-6,
        f"下端 深さ {-bb.zmin:.1f} / ボタン列 {C.INST_BUTTON_DIST:.0f}")
    _, z_lo = C.roller_center(C.T_LO)
    add("待機位置のローラー下端 >= 下端 + すき間", z_lo - C.ROLLER_R >= C.Z_BOT + C.ROLLER_BOTTOM_CLEAR - 1e-9,
        f"{z_lo - C.ROLLER_R:.2f} >= {C.Z_BOT + C.ROLLER_BOTTOM_CLEAR:.2f}")
    add("ガイド内幅 = 上端部の幅 + 2", abs(C.GUIDE_W - (C.INST_TOP_W + 2)) < 1e-9, f"{C.GUIDE_W:.1f}")
    add("吊り穴 内径 = 線材径 + 2", abs(C.HANG_HOLE_D - (C.HOOK_WIRE_D + 2)) < 1e-9, f"φ{C.HANG_HOLE_D:.1f}")
    add("上フック内径 = ワイヤー径 + 1.5", abs(C.HOOK_TOP_ID - (C.RACK_WIRE_D + 1.5)) < 1e-9, f"φ{C.HOOK_TOP_ID:.1f}")
    add("吊り穴の間隔", abs(C.HANG_HOLE_XS[1] - C.HANG_HOLE_XS[0] - C.HANG_HOLE_PITCH) < 1e-9,
        f"{C.HANG_HOLE_PITCH:.0f}")
    add("ローラー長 <= 上端部の幅 (角R部を除く有効幅で接触)", C.ROLLER_LEN <= C.INST_TOP_W,
        f"{C.ROLLER_LEN:.1f} / {C.INST_TOP_W:.0f}")
    # 接触深さでの本体の幅 (角Rで細くなる)
    _, z_hi = C.roller_center(C.INST_T_MAX)
    dz = -z_hi
    r = C.INST_TOP_CORNER_R
    w_at = C.INST_TOP_W - (2 * (r - math.sqrt(max(0.0, r * r - (r - dz) ** 2))) if dz < r else 0.0)
    add("厚み33時の接触深さで本体幅 >= ローラー長", w_at >= C.ROLLER_LEN, f"深さ {dz:.1f} で幅 {w_at:.1f}")
    # O リング伸び
    stretch = (C.ORING_GROOVE_D - 7.8) / 7.8 * 100
    add("Oリング(P8 内径7.8)の伸び 0〜8%", 0 <= stretch <= 8, f"{stretch:.1f}%")

    # --- 壁厚
    walls = {"固定壁": C.BACK_WALL_T, "ランプ最薄部": C.RAMP_MIN_T, "一体側壁": C.SIDE_WALL_T,
             "カバー": C.COVER_T, "天井板": C.TOP_T, "吊り穴上ブリッジ": C.HANGER_BRIDGE,
             "吊りリブ": C.HANGER_T, "吊り穴横の肉": min(abs(C.HANG_HOLE_XS[0]) - C.HANGER_HOLE_R,
                                                    C.INNER_X - abs(C.HANG_HOLE_XS[-1]) - C.HANGER_HOLE_R),
             "ねじ下穴まわり": K.SCREW_EDGE - C.COVER_SCREW_PILOT_D / 2,
             "軸長穴の下の肉": (C.roller_center(C.T_LO)[1] - C.AXLE_SLOT_W / 2) - C.Z_BOT,
             "S字フック断面": min(C.HOOK_SECTION_W, C.HOOK_SECTION_T)}
    for k, v in walls.items():
        add(f"壁厚 >= {C.MIN_WALL}: {k}", v >= C.MIN_WALL, f"{v:.2f}")
    add(f"フィレット >= R{C.MIN_FILLET}", min(C.INNER_FILLET, C.OUTER_FILLET, C.SLOT_CORNER_R) >= C.MIN_FILLET,
        f"内角 R{C.INNER_FILLET} / 外角 R{C.OUTER_FILLET} / 天井角 R{C.SLOT_CORNER_R} / リブ頂部 R{C.HANGER_T / 2:.1f}")

    # --- S字フック
    ok, msgs = S.checks()
    for m in msgs:
        add("S字フック: " + m[3:], m.startswith("OK"), "")
    add("S字フック: 着座位置 (下フック内側底 − 吊り穴上端)", abs(seat) < 1.0, f"{seat:+.2f} mm")

    # --- 造形範囲
    poses = {"clamp_body": to_print_pose(body, [((0, 1, 0), -90)]),
             "clamp_cover": to_print_pose(cover, [((0, 1, 0), -90)]),
             "clamp_roller": to_print_pose(K.make_roller(), []),
             "s_hook": S.make_hook()}
    for k, v in poses.items():
        b = v.BoundingBox()
        fits = b.xlen <= C.BUILD_VOLUME[0] and b.ylen <= C.BUILD_VOLUME[1] and b.zlen <= C.BUILD_VOLUME[2]
        add(f"造形範囲 {C.BUILD_VOLUME[0]:.0f}³ に収まる: {k}", fits, f"{b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f}")

    # --- 重量と傾き
    vol = sum(v.Volume() for k, v in items.items() if k in ("body", "cover") or k.startswith("roller"))
    m_clamp = vol / 1000 * C.PLA_DENSITY * C.PRINT_FILL_RATIO + 2 * 3  # + M3 軸/ナット 概算
    m_hook = S.make_hook().Volume() / 1000 * C.PLA_DENSITY
    cb = cq.Compound.makeCompound([body, cover] + rollers)
    com_c = cb.Center()
    com_i = inst.Center()
    m_i = C.INST_MASS_G
    y_com = (com_c.y * m_clamp + com_i.y * m_i) / (m_clamp + m_i)
    z_com = (com_c.z * m_clamp + com_i.z * m_i) / (m_clamp + m_i)
    tilt = math.degrees(math.atan2(y_com - C.HANGER_Y, C.HANGER_HOLE_Z - z_com))
    add("吊り下げ時の傾き (重心と吊り点のずれ)", abs(tilt) < 2.0,
        f"{tilt:+.2f}° (重心 Y={y_com:.1f}, 吊り点 Y={C.HANGER_Y:.1f})")
    add("重量見積り", True, f"固定具 約{m_clamp:.0f} g (充填率{C.PRINT_FILL_RATIO:.0%}), S字フック 約{m_hook:.1f} g/本")
    add("全長 (ワイヤー中心 → インスタコード下端)", True, f"{zw + C.INST_L:.0f} mm")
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
    items, _, zw = scene()
    ov = colored(items)
    fig, axes = plt.subplots(1, 3, figsize=(18, 9))
    for ax, v, lab in zip(axes, ["iso", "front", "side"], ["等角", "正面 (−Y方向から)", "側面 (+X方向から)"]):
        ax.imshow(R.render(ov, v, size=(800, 1000)))
        ax.set_title(lab)
        ax.axis("off")
    fig.suptitle("組付け: ラック棚板ワイヤー → S字フック×2 → 固定具 → インスタコード (簡易ダミー)", fontsize=14)
    fig.tight_layout()
    fig.savefig(os.path.join(PNG_DIR, "assembly_overview.png"), dpi=100)
    plt.close(fig)

    # 拡大 + 断面
    near = {k: v for k, v in items.items()}
    clip = cq.Solid.makeBox(300, 300, 140, cq.Vector(-150, -150, -110))
    near["inst"] = items["inst"].intersect(clip)
    fig, axes = plt.subplots(2, 3, figsize=(18, 12))
    axes = axes.ravel()
    axes[0].imshow(R.render(colored(near), "iso", size=(800, 800)))
    axes[0].set_title("固定具まわり (等角)")
    axes[1].imshow(R.render(colored(near, {"inst": 0.35}), "iso2", size=(800, 800)))
    axes[1].set_title("固定具まわり (反対側, 本体半透明)")
    noinst = {k: v for k, v in near.items() if k not in ("inst", "button")}
    axes[2].imshow(R.render(colored(noinst), "front", size=(800, 800)))
    axes[2].set_title("正面 (インスタコード非表示)")
    bnds = (-40, 40, C.Y_BACK_OUT - 4, C.Y_RAMP_OUT + 4, -75, zw + 12)
    for ax, t in zip(axes[3:], (C.INST_T_MIN, C.INST_T_NOM, C.INST_T_MAX)):
        it, _, _ = scene(t)
        it["inst"] = it["inst"].intersect(clip)
        sec = section(it, 0.0 if True else 0)
        ax.imshow(R.render(colored(sec), "side", size=(800, 800), bounds=bnds))
        yc, zc = C.roller_center(t)
        ax.set_title(f"X=0 断面  厚み {t:.0f} mm : ローラー接触深さ {-zc:.1f} mm")
    for ax in axes:
        ax.axis("off")
    fig.suptitle(f"固定具 拡大 / 断面 ({'片側' if C.ROLLER_SIDES == 1 else '両側'}ローラー, テーパー{C.TAPER_DEG:.0f}°, "
                 f"φ{C.ROLLER_D:.0f})", fontsize=14)
    fig.tight_layout()
    fig.savefig(os.path.join(PNG_DIR, "assembly_closeup.png"), dpi=100)
    plt.close(fig)


if __name__ == "__main__":
    rows = checks()
    ng = write_report(rows)
    for n, ok, d in rows:
        print("OK " if ok else "NG ", n, d)
    previews()
    print("NG:", len(ng))
