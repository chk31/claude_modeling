"""
手順2: くさびローラー機構の成立性検討

テーパー角 x ローラー径 x 片側/両側 の組み合わせについて、
本体厚み 27 / 30 / 33mm のときのローラー位置を計算し、ロックが効くかを判定する。

判定項目
  (1) 収まり   : 待機位置(厚み T_LO)のローラー下端が固定具下端より上にあるか
                 = ローラーの可動範囲がスロット深さ(ボタン列-5mm)に収まるか
  (2) 自己ロック: ローラーは2接点の2力部材なので、接触力は法線から a/2 傾く。
                 必要摩擦係数 mu_req = tan(a/2)。Oリング想定 mu と比べ 安全率>=2 で OK
  (3) 挟み力   : 片側 N = W / (tan(a/2) + mu_pad)  両側 N = W / (2 tan(a/2))
出力: docs/wedge_analysis.md, png/wedge_analysis.png
"""
import math
import os

import config as C

HERE = os.path.dirname(os.path.abspath(__file__))
THICKNESSES = [C.INST_T_MIN, C.INST_T_NOM, C.INST_T_MAX]
ANGLES = [8.0, 10.0, 12.0, 15.0, 18.0]
DIAMETERS = [10.0, 12.0, 14.0]
SIDES = [1, 2]
LOCK_SF = 2.0


def geometry(alpha_deg, d, sides):
    """config と同じ式で、任意の (角度, 径, 片/両側) のローラー位置関数を返す"""
    ta, ca = math.tan(math.radians(alpha_deg)), math.cos(math.radians(alpha_deg))
    r = d / 2.0

    def yface(t):
        return t if sides == 1 else C.Y_MID + t / 2.0

    z_top = C.Z_TOP_IN - C.PAD_T - C.ROLLER_TOP_CLEAR - r
    y0 = yface(C.T_HI) + r + r / ca - z_top * ta

    def center(t):
        yc = yface(t) + r
        return yc, (yc + r / ca - y0) / ta

    return center, y0, r, ta


def evaluate(alpha_deg, d, sides):
    center, y0, r, ta = geometry(alpha_deg, d, sides)
    z = {t: center(t)[1] for t in THICKNESSES}
    z_rest = center(C.T_LO)[1]
    z_hi = center(C.T_HI)[1]
    bottom = z_rest - r
    fit = bottom >= C.Z_BOT + C.ROLLER_BOTTOM_CLEAR
    mu_req = math.tan(math.radians(alpha_deg / 2.0))
    lock_oring = C.MU_ROLLER_ORING / mu_req
    lock_pla = C.MU_ROLLER_PLA / mu_req
    if sides == 1:
        n = C.INST_WEIGHT_N / (mu_req + C.MU_PAD)
    else:
        n = C.INST_WEIGHT_N / (2 * mu_req)
    lock = lock_oring >= LOCK_SF
    return dict(alpha=alpha_deg, d=d, sides=sides, z=z, z_rest=z_rest, z_hi=z_hi,
                travel=z_hi - z_rest, bottom=bottom, fit=fit, mu_req=mu_req,
                sf_oring=lock_oring, sf_pla=lock_pla, n=n, lock=lock,
                ok=fit and lock, per_mm=1.0 / ta / (1 if sides == 1 else 2))


def table_md(rows):
    h = ("| 方式 | テーパー角 | ローラー径 | 27mm 接触深さ | 30mm | 33mm | 待機位置 下端 | 可動量 | "
         "収まり | mu_req=tan(a/2) | ロック安全率 Oリング / PLA | 挟み力 N | 判定 |\n"
         "|---|---|---|---|---|---|---|---|---|---|---|---|---|\n")
    out = h
    for e in rows:
        out += ("| {s} | {a:.0f}° | φ{d:.0f} | {z27:.1f} | {z30:.1f} | {z33:.1f} | {b:.1f} | {tr:.1f} | {fit} | "
                "{mu:.3f} | {so:.1f} / {sp:.1f} | {n:.0f} | {ok} |\n").format(
            s="片側" if e["sides"] == 1 else "両側", a=e["alpha"], d=e["d"],
            z27=-e["z"][C.INST_T_MIN], z30=-e["z"][C.INST_T_NOM], z33=-e["z"][C.INST_T_MAX],
            b=-e["bottom"], tr=e["travel"], fit="○" if e["fit"] else "× 深さ超過",
            mu=e["mu_req"], so=e["sf_oring"], sp=e["sf_pla"], n=e["n"],
            ok="**OK**" if e["ok"] else "NG")
    return out


def plot_default(path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon, Rectangle
    plt.rcParams["font.family"] = ["IPAGothic", "DejaVu Sans"]

    fig, axes = plt.subplots(1, 3, figsize=(15, 6.5), sharey=True)
    for ax, t in zip(axes, THICKNESSES):
        yc, zc = C.roller_center(t)
        # 固定具断面
        zb, zt = C.Z_BOT, C.Z_TOP_OUT
        ramp = [(C.y_ramp(zb), zb), (C.Y_RAMP_OUT, zb), (C.Y_RAMP_OUT, zt), (C.y_ramp(C.Z_TOP_IN), C.Z_TOP_IN)]
        top = [(C.Y_BACK_OUT, C.Z_TOP_IN), (C.Y_RAMP_OUT, C.Z_TOP_IN), (C.Y_RAMP_OUT, zt), (C.Y_BACK_OUT, zt)]
        for poly in (ramp, top):
            ax.add_patch(Polygon(poly, fc="#c9d6e8", ec="#3a5a80"))
        if C.ROLLER_SIDES == 1:
            ax.add_patch(Rectangle((C.Y_BACK_OUT, zb), C.BACK_WALL_T, zt - zb, fc="#c9d6e8", ec="#3a5a80"))
            ax.add_patch(Rectangle((-C.PAD_T, zb), C.PAD_T, -zb, fc="#f2b84b", ec="none"))
            y_body0 = 0.0
        else:
            y_body0 = C.Y_MID - t / 2
            yl, _ = 2 * C.Y_MID - yc, zc
            ax.add_patch(Polygon([(2 * C.Y_MID - p[0], p[1]) for p in ramp], fc="#c9d6e8", ec="#3a5a80"))
            ax.add_patch(Circle((yl, zc), C.ROLLER_R, fc="#e06060", ec="k"))
        # 本体
        ax.add_patch(Rectangle((y_body0, -90), t, 90, fc="#dddddd", ec="#555", hatch="//", alpha=0.7))
        ax.axhline(-(C.INST_BUTTON_DIST), color="purple", ls=":", lw=1)
        ax.text(y_body0 + 1, -C.INST_BUTTON_DIST - 3, "ボタン列", color="purple", fontsize=9)
        # ローラー 可動範囲
        y_lo, z_lo = C.roller_center(C.T_LO)
        y_hi, z_hi = C.roller_center(C.T_HI)
        ax.plot([y_lo, y_hi], [z_lo, z_hi], "k--", lw=0.8)
        ax.add_patch(Circle((y_lo, z_lo), C.ROLLER_R, fc="none", ec="gray", ls=":"))
        ax.add_patch(Circle((y_hi, z_hi), C.ROLLER_R, fc="none", ec="gray", ls=":"))
        ax.add_patch(Circle((yc, zc), C.ROLLER_R, fc="#e06060", ec="k"))
        ax.plot([yc], [zc], "k+")
        ax.annotate(f"接触深さ {-zc:.1f}", (y_face_x(t), zc), (y_face_x(t) + 14, zc + 12),
                    arrowprops=dict(arrowstyle="->"), fontsize=9)
        ax.axhline(C.Z_BOT, color="#3a5a80", lw=0.6)
        ax.set_title(f"厚み {t:.0f} mm")
        ax.set_aspect("equal")
        ax.set_xlim(C.Y_BACK_OUT - 5, C.Y_RAMP_OUT + 5)
        ax.set_ylim(-65, C.Z_TOP_OUT + 3)
        ax.set_xlabel("Y [mm] (厚み方向)")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("Z [mm] (0 = 本体上端)")
    fig.suptitle(f"くさびローラー位置  ({'片側' if C.ROLLER_SIDES == 1 else '両側'} / テーパー {C.TAPER_DEG:.0f}° / "
                 f"ローラー φ{C.ROLLER_D:.0f})   点線: 可動範囲の上下端 (厚み {C.T_HI:.0f} / {C.T_LO:.0f})")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def y_face_x(t):
    return C.y_face(t)


def main():
    rows = [evaluate(a, d, s) for s in SIDES for a in ANGLES for d in DIAMETERS]
    default = evaluate(C.TAPER_DEG, C.ROLLER_D, C.ROLLER_SIDES)
    # config の式と一致しているか自己確認
    for t in THICKNESSES:
        assert abs(C.roller_center(t)[1] - default["z"][t]) < 1e-9
    focus = [e for e in rows if e["d"] == C.ROLLER_D]
    md = "# くさびローラー機構 検討表\n\n"
    md += ("自動生成: `python wedge_analysis.py`。値はすべて mm。"
           "「接触深さ」= 本体上端からローラー接触点(=ローラー中心高さ)までの距離。\n\n")
    md += "## 前提\n\n"
    md += (f"- スロット深さ (固定具下端) = ボタン列 {C.INST_BUTTON_DIST:.0f} - {C.BUTTON_MARGIN:.0f} = **{C.SLOT_DEPTH:.0f}**\n"
           f"- ローラー可動範囲 = 厚み {C.T_LO:.0f}〜{C.T_HI:.0f} (対応範囲 {C.INST_T_MIN:.0f}〜{C.INST_T_MAX:.0f} の外側に ±{C.T_TRAVEL_MARGIN:.0f}: "
           "Oリング/パッドの潰れ代と入れ始めの余裕)\n"
           f"- ローラー最上位置: 上端が天井パッド面から {C.ROLLER_TOP_CLEAR:.0f} 下 / 最下位置: 下端が固定具下端から {C.ROLLER_BOTTOM_CLEAR:.0f} 以上上\n"
           f"- 荷重 W = {C.INST_MASS_G:.0f} g = {C.INST_WEIGHT_N:.2f} N, 摩擦係数: Oリング {C.MU_ROLLER_ORING}, PLA {C.MU_ROLLER_PLA}, パッド {C.MU_PAD}\n"
           f"- ロック判定: 必要摩擦係数 tan(a/2) に対し Oリング摩擦の安全率 >= {LOCK_SF:.0f}\n"
           "- 片側方式: 厚み変化 6mm をローラー1個で吸収 → 可動量 = (6+2)/tan(a)。両側方式: 片側あたり半分\n\n")
    md += f"## ローラー径 φ{C.ROLLER_D:.0f} での比較 (主表)\n\n" + table_md(focus)
    md += "\n## 全組み合わせ\n\n" + table_md(rows)
    md += "\n## 結論\n\n"
    e8 = evaluate(8.0, C.ROLLER_D, 1)
    md += (f"- **要望初期値 (片側 / 8° / φ12) は NG**: 厚み 6mm の差を 8° のランプで吸収するとローラーが "
           f"{e8['travel']:.0f}mm 上下し、待機位置の下端が上端から {-e8['bottom']:.0f}mm (> スロット深さ {C.SLOT_DEPTH:.0f}) に達して"
           "ボタン列に干渉する。ロック自体 (自己ロック) は 8° の方が強い。\n")
    md += "- 成立する組み合わせ (φ{:.0f}): ".format(C.ROLLER_D) + ", ".join(
        f"{'片側' if e['sides'] == 1 else '両側'} {e['alpha']:.0f}°" for e in focus if e["ok"]) + "\n"
    md += (f"- **採用 (config.py 初期値): {'片側' if C.ROLLER_SIDES == 1 else '両側'} / テーパー {C.TAPER_DEG:.0f}° / φ{C.ROLLER_D:.0f}**。"
           f"可動量 {default['travel']:.1f}mm がスロット深さに収まり、必要摩擦係数 {default['mu_req']:.3f} に対して"
           f" Oリングで安全率 {default['sf_oring']:.1f}、Oリング無しの PLA ローラーでも {default['sf_pla']:.1f}。"
           f"挟み力は約 {default['n']:.0f} N と小さく、本体を傷めにくい。\n")
    md += ("- 8° を維持したい場合は `ROLLER_SIDES = 2` (両側) + `TAPER_DEG = 8` でも成立する (可動量は限界に近い)。"
           "ただしローラー・軸が2組になり、本体が浮動支持になる。\n")
    md += ("- 厚み 1mm あたりのローラー移動量 = 1/tan(a) (片側)。15° で約 3.7mm/mm: "
           "Oリングが 0.3mm 潰れるとローラーは約 1.1mm 下がってロックする。\n\n")
    md += "![ローラー位置](../png/wedge_analysis.png)\n"
    with open(os.path.join(HERE, "docs", "wedge_analysis.md"), "w") as f:
        f.write(md)
    plot_default(os.path.join(HERE, "png", "wedge_analysis.png"))
    print(table_md(focus))
    print("default:", {k: (round(v, 2) if isinstance(v, float) else v) for k, v in default.items() if k != "z"})
    return default


if __name__ == "__main__":
    main()
