"""
全出力を再生成する:  python build_all.py
  1. くさびローラー検討表   docs/wedge_analysis.md, png/wedge_analysis.png
  2. STL                    stl/*.stl
  3. 各パーツ 3方向ビュー   png/*_views.png
  4. 組付けプレビュー/チェック png/assembly_*.png, docs/check_report.md
"""
import os
import sys

import cadquery as cq

import assembly
import clamp as K
import config as C
import render as R
import s_hook as S
import gen_readme_vars
import wedge_analysis
import wedge_proto as P
from cqutil import PNG_DIR, to_print_pose


def dims(s):
    b = s.BoundingBox()
    return f"{b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f} mm"


def part_views():
    col = assembly.COL
    # S字フック (使用姿勢: フック平面 = YZ)
    hook = S.make_hook()
    hook_use = hook.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 1, 1), 120)
    R.three_view([(hook_use, col["hook"], 1)], f"S字フック (使用姿勢)  外形 {dims(hook)} [印刷姿勢]",
                 os.path.join(PNG_DIR, "s_hook_views.png"),
                 print_items=[(hook, col["hook"], 1)],
                 extra_text=None)
    # 固定具 本体
    body = K.make_body()
    R.three_view([(body, col["body"], 1)], f"固定具 本体 (使用姿勢)  外形 {dims(body)}",
                 os.path.join(PNG_DIR, "clamp_body_views.png"),
                 print_items=[(to_print_pose(body, [((0, 1, 0), -90)]), col["body"], 1)])
    cover = K.make_cover()
    R.three_view([(cover, col["cover"], 1)], f"固定具 カバー (使用姿勢)  外形 {dims(cover)}",
                 os.path.join(PNG_DIR, "clamp_cover_views.png"),
                 print_items=[(to_print_pose(cover, [((0, 1, 0), -90)]), col["cover"], 1)])
    core, orings = K.roller_in_use(t=C.INST_T_NOM)
    R.three_view([(core, col["roller"], 1), (orings, col["oring"], 1)],
                 f"ローラー + Oリング P8×{C.ORING_COUNT}  芯 {dims(K.make_roller())}",
                 os.path.join(PNG_DIR, "clamp_roller_views.png"),
                 print_items=[(K.make_roller(), col["roller"], 1)])
    # 固定具 一式 (インスタコードなし)
    items, _, _ = assembly.scene(with_rack=False, with_inst=False)
    items = {k: v for k, v in items.items() if not k.startswith("hook")}
    R.three_view(assembly.colored(items), "固定具 組立 (本体 + カバー + ローラー + パッド)",
                 os.path.join(PNG_DIR, "clamp_assembled_views.png"),
                 print_items=assembly.colored(assembly.section(items)),
                 print_title="X=0 断面 (+X方向から, 厚み30mm 位置のローラー)", print_view="side")
    # 試作
    b, c, r_, o = P.assembled()
    it = {"body": b, "cover": c, "roller": r_, "oring": o}
    R.three_view(assembly.colored(it), f"試作: くさびローラー機構 (幅 {C.PROTO_W:.0f}mm 切り出し)",
                 os.path.join(PNG_DIR, "proto_wedge_views.png"),
                 print_items=assembly.colored(assembly.section(it, 0.0)),
                 print_title="X=0 断面 (+X方向から)", print_view="side")


def main():
    print("== 1. wedge analysis")
    wedge_analysis.main()
    print("== 2. STL")
    P.build()
    S.build()
    K.build()
    print("== 3. part views")
    part_views()
    print("== 4. assembly")
    rows = assembly.checks()
    ng = assembly.write_report(rows)
    assembly.previews()
    gen_readme_vars.main()
    print(f"checks: {len(rows) - len(ng)}/{len(rows)} OK")
    for n, ok, d in ng:
        print("NG", n, d)
    return 1 if ng else 0


if __name__ == "__main__":
    sys.exit(main())
