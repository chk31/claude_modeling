"""
共通寸法 (すべて mm / 度 / g)

インスタコード吊り下げ収納パーツ一式のパラメータをここに集約する。
各パーツのスクリプト (s_hook.py / clamp.py / wedge_proto.py / assembly.py) は
このファイルだけを参照する。値を変えたら `python build_all.py` で全出力を再生成。

座標系 (固定具・組付け時の「使用姿勢」):
    X : インスタコード上端部の幅方向 (左右)。X=0 が上端部の中心
    Y : インスタコードの厚み方向。Y=0 が固定壁(パッド面)= 本体の背面
    Z : 鉛直 (上が +)。Z=0 が天井(パッド面)= 本体の上端
"""
import math

# =============================================================================
# 1. 対象物: インスタコード
# =============================================================================
INST_W = 210.0              # 外形 幅 (公開値)
INST_L = 420.0              # 外形 長さ (公開値)
INST_H_MAX = 50.0           # ボタン等を含む最大厚み (公開値)
INST_MASS_G = 660.0         # 重量
INST_T_NOM = 30.0           # 上端部の厚み (ボタンを含まない本体, 実測 約30)
INST_T_MIN = 27.0           # 挟み込み対応範囲 下限
INST_T_MAX = 33.0           # 挟み込み対応範囲 上限
INST_BUTTON_DIST = 50.0     # 上端からボタン列までの距離 (仮・要実測)
INST_TOP_W = 60.0           # 上端部の幅 (仮・要実測)
INST_TOP_CORNER_R = 10.0    # 上端の角R (仮・要実測)
# 組付けプレビュー用ダミー形状のみで使う値 (設計寸法には影響しない)
INST_NECK_LEN = 120.0       # 上端部(幅 INST_TOP_W)が続く長さ (ダミー)
INST_BUTTON_PROTRUDE = 5.0  # ボタンの突出 (ダミー)

# =============================================================================
# 2. ラック: ルミナス
# =============================================================================
RACK_WIRE_D = 5.0           # 棚板ワイヤー径 (仮・要実測)

# =============================================================================
# 3. 共通インターフェース (S字フック <-> 固定具)
# =============================================================================
HOOK_WIRE_D = 6.0                   # S字フック線材の公称径 (円形 φ6 相当)
HANG_HOLE_D = HOOK_WIRE_D + 2.0     # 固定具の吊り穴 内径 = 線材径 + 2
HANG_HOLE_PITCH = 40.0              # 吊り穴の間隔 (2点吊りで回転防止)
HANG_HOLE_COUNT = 2                 # 吊り穴の数

# =============================================================================
# 4. 印刷ルール (Bambu Lab A1 mini / PLA)
# =============================================================================
BUILD_VOLUME = (180.0, 180.0, 180.0)   # 造形範囲 X×Y×Z
MIN_WALL = 2.4              # 最小壁厚
MIN_FILLET = 3.0            # 曲がり角の最小フィレット
PLA_DENSITY = 1.24          # g/cm3 (重量見積り用)
PRINT_FILL_RATIO = 0.6      # 壁+インフィル込みの実効充填率 (重量見積り用)

# =============================================================================
# 5. パーツ1: S字フック (汎用, 2本使用)
#    平置き印刷。断面は「角を丸めた長方形」(上面R, 下面は小さな面取り)
# =============================================================================
HOOK_LENGTH = 60.0                  # 全長 (上フック外側頂部 〜 下フック外側底部)
HOOK_SECTION_W = HOOK_WIRE_D        # 断面 幅 (フックの平面内方向) = 線材径
HOOK_SECTION_T = 5.0                # 断面 厚み (印刷Z方向)
HOOK_SECTION_R = 1.5                # 断面 上側の角R
HOOK_SECTION_CHAMFER = 0.5          # 断面 下側(ベッド側)の面取り
HOOK_TOP_ID = RACK_WIRE_D + 1.5     # 上フック内径 = ワイヤー径 + 1.5
HOOK_BOTTOM_ID = 10.0               # 下フック内径 (吊り穴のブリッジ HANGER_T を抱える)
HOOK_TOP_TIP_LEN = 7.0              # 上フック先端の直線部長さ (返し込み)
HOOK_BOTTOM_TIP_LEN = 5.0           # 下フック先端の直線部長さ (返し込み)
HOOK_BARB_L = 3.0                   # 返しの長さ (先端方向)
HOOK_OPENING_CLEAR = 0.3            # 返しと相手(ワイヤー/リブ)の最小すき間
HOOK_TOP_BARB_H = HOOK_TOP_ID - RACK_WIRE_D - HOOK_OPENING_CLEAR   # 上の返し高さ (=1.2)
HOOK_BOTTOM_BARB_H = 0.8            # 下の返し高さ (吊り穴を通過できる大きさ)
HOOK_JOG_DEG = 40.0                 # 胴部のクランク角 (鉛直から)
HOOK_JOG_R = 6.0                    # 胴部クランクの曲げR (中心線)
HOOK_HOLE_PASS_CLEAR = 0.3          # 先端断面(返し込み)が吊り穴を通る余裕
HOOK_SAFETY_LOAD_FACTOR = 3.0       # 強度見積りの安全率 (衝撃・クリープ込み)
PLA_ALLOW_STRESS = 15.0             # PLA 長期許容応力の目安 [MPa]

# =============================================================================
# 6. パーツ2: インスタコード固定具 (くさびローラー式)
# =============================================================================
# --- 挟み込み部
PAD_T = 0.5                         # TPU/フェルト パッド用の逃げ
GUIDE_CLEAR = 1.0                   # 幅方向ガイドの片側すき間
GUIDE_W = INST_TOP_W + 2 * GUIDE_CLEAR   # ガイド内幅 (パッド面) = 上端部幅 + 2
BUTTON_MARGIN = 5.0                 # ボタン列との余裕
SLOT_DEPTH = INST_BUTTON_DIST - BUTTON_MARGIN   # スロット深さ (ボタン列 - 5 以下)

# --- くさびローラー
TAPER_DEG = 15.0          # テーパー角 (ランプ面と固定壁のなす角)  ※要望初期値 8° は検討表参照
ROLLER_SIDES = 1          # 1: 片側ローラー(反対側は固定壁)  2: 両側ローラー
ROLLER_D = 12.0           # ローラー有効径 (Oリング外径)
T_TRAVEL_MARGIN = 1.0     # 厚み範囲の外側に確保する可動余裕 (Oリング/パッドの潰れ分)
ROLLER_TOP_CLEAR = 2.0    # 最上位置のローラー上端 と 天井パッド面 のすき間
ROLLER_BOTTOM_CLEAR = 1.0 # 最下位置のローラー下端 と 固定具下端 のすき間
ROLLER_END_CLEAR = 0.8    # ローラー端面 と 側壁フィレット のすき間
ROLLER_END_CHAMFER = 1.0

# --- 摩擦係数 (ロック判定用の想定値)
MU_ROLLER_ORING = 0.5     # NBR Oリング 対 樹脂筐体
MU_ROLLER_PLA = 0.25      # PLAローラー(Oリングなし) 対 樹脂筐体
MU_PAD = 0.3              # 固定壁パッド(フェルト/TPU) 対 樹脂筐体 (控えめ)

# --- シャフト
AXLE_TYPE = "m3"          # "m3": M3ボルト/全ネジ   "printed": 印刷ピン
AXLE_D = 3.0 if AXLE_TYPE == "m3" else 5.0
AXLE_BORE_D = AXLE_D + 0.4          # ローラー中心穴
AXLE_SLOT_W = AXLE_D + 1.0          # 側壁の傾斜長穴の幅 (ローラーがランプに当たり軸は浮く)
AXLE_PROTRUDE = 4.0                 # 側壁外へのシャフト突出 (指で押し上げて解除)

# --- Oリング (JIS B2401 P8: 内径7.8 太さ1.9 を想定)
ORING_CS = 1.9
ORING_PROTRUDE = 0.5                # ローラー芯から出る量
ORING_COUNT = 4
ORING_GROOVE_W = 2.3

# --- 構造
BACK_WALL_T = 6.0         # 固定壁の厚み (パッド逃げを除く)
RAMP_MIN_T = 4.0          # ランプブロックの最薄部
SIDE_WALL_T = 5.0         # 一体側の側壁 (印刷時ベッド側)
COVER_T = 4.0             # 別体カバー(反対側の側壁)
TOP_T = 9.0               # 天井板の厚み
INNER_FILLET = MIN_FILLET # 内角フィレット (側壁とスロット面の内角)
CORNER_RELIEF_R = 3.0     # 固定壁-天井 内角の逃げ溝R (本体の角が角張っていても天井に当たるように)
CORNER_RELIEF_OFS = (0.5, 1.5)   # 逃げ溝中心の 角からのずれ (壁の中へ, 天井の中へ)
SLOT_CORNER_R = 4.0       # スロット天井の内角R (側壁内角R3と重なっても縮退しないよう > INNER_FILLET)
OUTER_FILLET = MIN_FILLET # 外角フィレット
ENTRY_CHAMFER = 1.5       # 差し込み口の面取り

# --- 吊りリブ (吊り穴×2)
HANGER_T = 6.0                      # リブ厚 (Y方向) = 吊り穴の長さ
HANGER_Y = INST_T_NOM / 2.0         # リブ(吊り点)中心のY = 本体厚みの中央 (重心の真上)
HANGER_HOLE_Z_GAP = 1.0             # 吊り穴下端 と 天井板上面フィレット上端 のすき間
HANGER_BRIDGE = 4.0                 # 吊り穴上のブリッジ高さ (>= MIN_WALL)
HANGER_HOLE_CHAMFER = 1.2           # 吊り穴両端の面取り (フックの曲がりを逃がす)

# --- カバー固定ボルト (M3 x 12 タッピング or インサート)
COVER_SCREW_D = 3.0
COVER_SCREW_CLEAR_D = 3.4           # カバー側 通し穴
COVER_SCREW_PILOT_D = 2.5           # 本体側 下穴 (M3 タッピング)。インサートなら 4.0 等
COVER_SCREW_DEPTH = 12.0

# --- 試作 (くさびローラー機構のみ)
PROTO_W = 20.0                      # 試作の切り出し幅 (X方向, パッド面間)

# =============================================================================
# 7. 派生値 (編集不要)
# =============================================================================
TAN_A = math.tan(math.radians(TAPER_DEG))
COS_A = math.cos(math.radians(TAPER_DEG))
ROLLER_R = ROLLER_D / 2.0
T_LO = INST_T_MIN - T_TRAVEL_MARGIN     # ローラー最下点 (待機位置) に対応する厚み
T_HI = INST_T_MAX + T_TRAVEL_MARGIN     # ローラー最上点に対応する厚み
Y_MID = INST_T_NOM / 2.0                # 両側ローラー時の中心面
INNER_W = GUIDE_W + 2 * PAD_T           # 印刷面での内幅
INNER_X = INNER_W / 2.0
Z_TOP_IN = PAD_T                        # 天井(印刷面)
Z_TOP_OUT = PAD_T + TOP_T
Z_BOT = -SLOT_DEPTH
ROLLER_LEN = INNER_W - 2 * (INNER_FILLET + ROLLER_END_CLEAR)
ROLLER_CORE_D = ROLLER_D - 2 * ORING_PROTRUDE
ORING_GROOVE_D = ROLLER_D - 2 * ORING_CS          # 溝底径 (Oリング内径相当)
HANGER_HOLE_R = HANG_HOLE_D / 2.0
HANGER_HOLE_Z = Z_TOP_OUT + OUTER_FILLET + HANGER_HOLE_Z_GAP + HANGER_HOLE_R
HANGER_TOP_Z = HANGER_HOLE_Z + HANGER_HOLE_R + HANGER_BRIDGE
HANG_HOLE_XS = [(i - (HANG_HOLE_COUNT - 1) / 2.0) * HANG_HOLE_PITCH for i in range(HANG_HOLE_COUNT)]
INST_WEIGHT_N = INST_MASS_G * 9.81e-3


def y_face(t):
    """ローラー側の本体表面 Y (厚み t のとき)"""
    return t if ROLLER_SIDES == 1 else Y_MID + t / 2.0


# ローラー最上位置 (厚み T_HI) の中心Z (天井パッド面 Z=0 から ROLLER_TOP_CLEAR 下)
Z_ROLLER_TOP = Z_TOP_IN - ROLLER_TOP_CLEAR - ROLLER_R - PAD_T
# ランプ面: y_ramp(z) = Y_RAMP0 + z * tan(a)   (+Y 側のランプ)
Y_RAMP0 = y_face(T_HI) + ROLLER_R + ROLLER_R / COS_A - Z_ROLLER_TOP * TAN_A


def y_ramp(z):
    return Y_RAMP0 + z * TAN_A


def roller_center(t):
    """厚み t の本体を挟んだときのローラー中心 (y, z)  (+Y 側)"""
    yc = y_face(t) + ROLLER_R
    zc = (yc + ROLLER_R / COS_A - Y_RAMP0) / TAN_A
    return yc, zc


Y_RAMP_OUT = y_ramp(Z_TOP_IN) + RAMP_MIN_T      # ランプブロック外面
if ROLLER_SIDES == 1:
    Y_BACK_IN = -PAD_T
    Y_BACK_OUT = -PAD_T - BACK_WALL_T
else:
    Y_BACK_IN = None
    Y_BACK_OUT = 2 * Y_MID - Y_RAMP_OUT
