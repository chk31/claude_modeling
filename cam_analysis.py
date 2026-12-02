"""
カムクリート機構の成立性検討

対数らせんカム r(θ) = r_hi·exp(tanψ·(φc − θ)) は、どの回転角でも接触法線と半径のなす角が ψ。
カムは軸で支えられた2力部材なので、ネックから受ける力は軸を通る → 摩擦/垂直力 = tanψ。
  自己ロック : tanψ < μ (安全率 μ / tanψ >= LOCK_SF)
  挟み力     : 左右のカムの摩擦で重量を受ける  2·N·tanψ = W  →  N = W / (2 tanψ)
  回転角     : δ(w) = ln(r(w)/r_hi) / tanψ,  r(w) = (x_pivot − w/2) / cosψ
出力: docs/cam_analysis.md, png/cam_analysis.png
"""
import math
import os

import config as C

HERE = os.path.dirname(os.path.abspath(__file__))
WIDTHS = [C.W_MIN, C.INST_TOP_W, C.W_MAX]
PSIS = [8.0, 10.0, 12.0, 15.0, 18.0]
RHIS = [12.0, 14.0, 16.0]
MAX_SWING = 80.0     # 開き〜閉じストッパー間の回転角の上限 [deg] (突起とストッパーが収まる範囲)


def evaluate(psi_deg, r_hi):
    tp, cp = math.tan(math.radians(psi_deg)), math.cos(math.radians(psi_deg))
    xp = C.W_HI / 2.0 + r_hi * cp

    def r(w):
        return (xp - w / 2.0) / cp

    def delta(w):
        return math.degrees(math.log(r(w) / r_hi) / tp)

    swing = delta(C.W_LO) - delta(C.W_OPEN)
    sf = C.MU_CAM / tp
    sf_pla = C.MU_CAM_PLA / tp
    n = C.INST_WEIGHT_N / (2 * tp)
    width = 2 * (xp + C.CAM_HUB_R + C.CAM_LUG_L + C.CAVITY_CLEAR + C.WALL)
    ok = sf >= C.LOCK_SF and swing <= MAX_SWING
    return dict(psi=psi_deg, r_hi=r_hi, xp=xp, d={w: delta(w) for w in WIDTHS}, swing=swing,
                r_lo=r(C.W_LO), sf=sf, sf_pla=sf_pla, n=n, width=width, ok=ok)


def table(rows):
    out = ("| ψ | r_hi | 幅{:.0f} 回転角 | 幅{:.0f} | 幅{:.0f} | 全回転範囲 | 最大半径 | 安全率 TPU / PLA | 挟み力 N (片側) | 本体幅 目安 | 判定 |\n"
           "|---|---|---|---|---|---|---|---|---|---|---|\n").format(*WIDTHS)
    for e in rows:
        out += ("| {psi:.0f}° | {rh:.0f} | {d0:.0f}° | {d1:.0f}° | {d2:.0f}° | {sw:.0f}° | {rl:.1f} | {sf:.1f} / {sp:.1f} | "
                "{n:.0f} | {wd:.0f} | {ok} |\n").format(
            psi=e["psi"], rh=e["r_hi"], d0=e["d"][WIDTHS[0]], d1=e["d"][WIDTHS[1]], d2=e["d"][WIDTHS[2]],
            sw=e["swing"], rl=e["r_lo"], sf=e["sf"], sp=e["sf_pla"], n=e["n"], wd=e["width"],
            ok="**OK**" if e["ok"] else ("NG 回転大" if e["sf"] >= C.LOCK_SF else "NG 滑る"))
    return out


def plot(path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    import clamp as K
    plt.rcParams["font.family"] = ["IPAGothic", "DejaVu Sans"]
    xo, zb, zt = K.body_extents()
    cx0, cx1, cz0, cz1 = K.cavity_bounds()
    fig, axes = plt.subplots(1, 4, figsize=(20, 5.6), sharey=True)
    cases = [("待機 (ネックなし)", None, C.DELTA_REST)] + [(f"ネック幅 {w:.0f} mm", w, C.cam_delta(w)) for w in WIDTHS]
    for ax, (title, w, d) in zip(axes, cases):
        ax.add_patch(Rectangle((-xo, zb), 2 * xo, zt - zb, fc="#dbe6f5", ec="#3a5a80"))
        ax.add_patch(Rectangle((-cx1, cz0), 2 * cx1, -cz0, fc="white", ec="none"))
        ax.add_patch(Rectangle((-C.X_SLOT, zb - 1), 2 * C.X_SLOT, -zb + 1 + cz0 + 0.1, fc="white", ec="none"))
        if w is not None:
            ax.add_patch(Rectangle((-w / 2, -70), w, 70 + C.NECK_TOP_Z, fc="#e6e6e6", ec="#555", hatch="//", alpha=0.8))
            xc, zc = C.contact_point(w)
            for s in (1, -1):
                ax.plot([s * xc], [zc], "ko", ms=4)
                ax.plot([s * C.PIVOT_X, s * xc], [C.PIVOT_Z, zc], "k--", lw=0.8)
            ax.annotate(f"接触深さ {C.NECK_TOP_Z - zc:.1f}\n回転 {math.degrees(d):.0f}°", (xc, zc), (xc - 25, zc - 22),
                        arrowprops=dict(arrowstyle="->"), fontsize=9)
        for s in (1, -1):
            for poly in K.cam_outline_2d(d):
                ax.add_patch(Polygon([(s * x, z) for x, z in poly], fc="#f08a6c", ec="#7a2f1d", lw=0.8))
            ax.plot([s * C.PIVOT_X], [C.PIVOT_Z], "k+")
        ax.set_title(title)
        ax.set_aspect("equal")
        ax.set_xlim(-xo - 4, xo + 4)
        ax.set_ylim(-72, zt + 4)
        ax.grid(alpha=0.25)
        ax.set_xlabel("X [mm]")
    axes[0].set_ylabel("Z [mm] (0 = 天井下面)")
    fig.suptitle(f"カム位置 (正面視)  ψ={C.CAM_PSI_DEG:.0f}°, r_hi={C.CAM_R_HI:.0f}, カム厚 {C.CAM_T:.0f}  "
                 "— 破線: 軸から接触点 (力の作用線)")
    fig.tight_layout()
    fig.savefig(path, dpi=105)
    plt.close(fig)


def main():
    rows = [evaluate(p, r) for p in PSIS for r in RHIS]
    cur = evaluate(C.CAM_PSI_DEG, C.CAM_R_HI)
    for w in WIDTHS:
        assert abs(math.degrees(C.cam_delta(w)) - cur["d"][w]) < 1e-9
    md = "# カムクリート機構 検討表\n\n自動生成: `python cam_analysis.py`\n\n## 前提\n\n"
    md += (f"- ネック幅 {C.W_MIN:.0f}〜{C.W_MAX:.0f} (仮の値 {C.INST_TOP_W:.0f} ± {C.INST_TOP_W_TOL:.0f})。"
           f"カムは幅 {C.W_LO:.0f} (閉じ側ストッパー = 待機) 〜 {C.W_OPEN:.0f} (開き側ストッパー = 差し込み時) を動く\n"
           f"- 荷重 W = {C.INST_WEIGHT_N:.2f} N、カム {C.CAM_MATERIAL} の摩擦係数 μ = {C.MU_CAM} (PLA 参考 {C.MU_CAM_PLA})、要求安全率 {C.LOCK_SF}\n"
           f"- 回転角は幅 {C.W_HI:.0f} に接する姿勢を 0° とし、閉じる向きを + とする\n"
           f"- 判定: 安全率 >= {C.LOCK_SF} かつ 全回転範囲 <= {MAX_SWING:.0f}°\n\n")
    md += "## 結果\n\n" + table(rows)
    md += (f"\n## 採用値: ψ = {C.CAM_PSI_DEG:.0f}°, r_hi = {C.CAM_R_HI:.0f}\n\n"
           f"- 必要摩擦係数 tanψ = {C.TAN_PSI:.3f}。TPU カムで安全率 {cur['sf']:.1f}"
           f" (PLA カムでは {cur['sf_pla']:.1f} で不足 → PLA で作る場合は接触面にゴムシートを貼る)\n"
           f"- 挟み力は片側 約 {cur['n']:.0f} N。重さに比例して増え、それ以上は締まらないので本体を傷めない\n"
           f"- 幅 {C.W_MIN:.0f}/{C.INST_TOP_W:.0f}/{C.W_MAX:.0f} の回転角 {cur['d'][WIDTHS[0]]:.0f}° / {cur['d'][WIDTHS[1]]:.0f}° / "
           f"{cur['d'][WIDTHS[2]]:.0f}°、全回転範囲 {cur['swing']:.0f}°\n"
           "- ψ を小さくすると安全率は上がるが回転範囲が増えてカムと本体が大きくなる。"
           "大きくすると小型になるが滑りやすくなる。12° は TPU で余裕を保ちつつ本体幅を抑えるバランス点\n\n")
    md += "![カム位置](../png/cam_analysis.png)\n"
    with open(os.path.join(HERE, "docs", "cam_analysis.md"), "w") as f:
        f.write(md)
    plot(os.path.join(HERE, "png", "cam_analysis.png"))
    print(table([r for r in rows if r["r_hi"] == C.CAM_R_HI]))
    return cur


if __name__ == "__main__":
    main()
