"""
全出力を再生成する:  python build_all.py
  1. カム機構の検討表       docs/cam_analysis.md, png/cam_analysis.png
  2. STL                    stl/*.stl (印刷姿勢)
  3. 各パーツ 3方向ビュー   png/*_views.png
  4. 組付けプレビュー/チェック png/assembly_*.png, png/insertion_steps.png, docs/check_report.md
  5. README の変数一覧
"""
import os
import sys

import cadquery as cq

import assembly
import cam_analysis
import clamp as K
import config as C
import gen_readme_vars
import render as R
import s_hook as S
from cqutil import PNG_DIR, to_print_pose


def dims(s):
    b = s.BoundingBox()
    return f"{b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f} mm"


def part_views(body):
    col = assembly.COL
    hook = S.make_hook()
    hook_use = hook.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 1, 1), 120)
    R.three_view([(hook_use, col["hook"], 1)], f"S字フック (使用姿勢)  外形 {dims(hook)} [印刷姿勢]",
                 os.path.join(PNG_DIR, "s_hook_views.png"), print_items=[(hook, col["hook"], 1)])
    R.three_view([(body, col["body"], 1)], f"固定具 本体 (使用姿勢)  外形 {dims(body)}",
                 os.path.join(PNG_DIR, "clamp_body_views.png"),
                 print_items=[(to_print_pose(body, K.PRINT_ROT), col["body"], 1)],
                 print_title="印刷姿勢 (背面をベッドへ, Z = 積層方向)")
    cam = assembly.cam_local()
    cam_use = K.cam_in_use(C.cam_delta(C.INST_TOP_W), +1, cam)
    R.three_view([(cam_use, col["cam"], 1)], f"カム (右, 使用位置)  外形 {dims(cam)}  {C.CAM_MATERIAL} ×2",
                 os.path.join(PNG_DIR, "clamp_cam_views.png"),
                 print_items=[(to_print_pose(cam, K.PRINT_ROT), col["cam"], 1)],
                 print_title="印刷姿勢 (背面をベッドへ, 面取り側が上)")
    items, _, _ = assembly.scene(body=body, with_rack=False, with_inst=False)
    items = {k: v for k, v in items.items() if not k.startswith("hook")}
    R.three_view(assembly.colored(items), "固定具 組立 (本体 + カム×2 + M4 ボルト + パッド)",
                 os.path.join(PNG_DIR, "clamp_assembled_views.png"),
                 print_items=assembly.colored(items), print_title="背面", print_view="back")


def main():
    print("== 1. cam analysis")
    cam_analysis.main()
    print("== 2. STL")
    body, _ = K.build()
    S.build()
    print("== 3. part views")
    part_views(body)
    print("== 4. assembly")
    rows = assembly.checks()
    ng = assembly.write_report(rows)
    assembly.previews()
    assembly.insertion_preview()
    gen_readme_vars.main()
    print(f"checks: {len(rows) - len(ng)}/{len(rows)} OK")
    for n, ok, d in ng:
        print("NG", n, d)
    return 1 if ng else 0


if __name__ == "__main__":
    sys.exit(main())
