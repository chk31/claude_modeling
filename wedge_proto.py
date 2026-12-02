"""
手順1: くさびローラー機構だけの試作パーツ

固定具と同じ断面を幅 PROTO_W だけ切り出したもの (吊りリブなし)。
本体・カバー・ローラーの寸法関係は完成品と同一なので、
テーパー角/ローラー径/Oリングの組み合わせを短時間・少量の材料で確かめられる。

試し方: 厚み 27/30/33mm の板 (段ボールや板材を重ねたもの) を下から差し込み、
手を離して保持するか、少し持ち上げてローラー軸を押し上げると抜けるかを確認する。
"""
import config as C
from clamp import make_body, make_cover, make_roller, roller_in_use
from cqutil import export_stl, to_print_pose

INNER = C.PROTO_W + 2 * C.PAD_T
ROLLER_LEN = INNER - 2 * (C.INNER_FILLET + C.ROLLER_END_CLEAR)
N_ORING = 1


def build(export=True):
    body = make_body(INNER, with_hanger=False)
    cover = make_cover(INNER)
    roller = make_roller(ROLLER_LEN, N_ORING)
    if export:
        export_stl(to_print_pose(body, [((0, 1, 0), -90)]), "proto_wedge_body.stl")
        export_stl(to_print_pose(cover, [((0, 1, 0), -90)]), "proto_wedge_cover.stl")
        export_stl(to_print_pose(roller, []), "proto_wedge_roller.stl")
    return body, cover, roller


def assembled(t=C.INST_T_NOM):
    body, cover, _ = build(export=False)
    core, orings = roller_in_use(ROLLER_LEN, t, n_oring=N_ORING)
    return body, cover, core, orings


if __name__ == "__main__":
    b, c, r = build()
    for n, s in (("body", b), ("cover", c), ("roller", r)):
        bb = s.BoundingBox()
        print(n, f"{bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}", f"{s.Volume()/1000:.1f} cm3", s.isValid())
