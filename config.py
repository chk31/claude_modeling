"""
共通寸法 (すべて mm / 度 / g)

インスタコード吊り下げ収納パーツ一式のパラメータをここに集約する。
各パーツのスクリプト (s_hook.py / clamp.py / cam_analysis.py / assembly.py) は
このファイルだけを参照する。値を変えたら `python build_all.py` で全出力を再生成。

座標系 (固定具・組付け時の「使用姿勢」):
    X : ネック(上端部)の幅方向 (左右)。X=0 がネック中心
    Y : 厚み方向 (+Y = 手前)。Y=0 = ネック背面 = 背板のパッド面。ネックは +Y 側から差し込む
    Z : 鉛直 (上が +)。Z=0 = ネック上端 = 天井ブリッジ下面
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
INST_TOP_W = 60.0           # 上端部(ネック)の幅 (仮・要実測)
INST_TOP_W_TOL = 2.0        # ネック幅の対応範囲 ± (仮の値なので余裕を持たせる)
INST_TOP_CORNER_R = 10.0    # 上端の角R (仮・要実測)
INST_EDGE_R = 3.0           # ネック側面の稜線R (想定。カムはこの内側の平らな面に当たる)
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
# 6. パーツ2: インスタコード固定具 (カムクリート式・前から差し込み)
#    ネックを左右から一対の対数らせんカムで挟む。前(+Y)から押し込むとカムが開き、
#    手を離すと自重でネックがわずかに下がり、摩擦でカムが閉じる向きに回って自己ロック。
#    外すときは少し持ち上げて(カムが開く)手前に引く。
# =============================================================================
# --- カム (左右1個ずつ, 軸 = Y)
CAM_PSI_DEG = 12.0        # カム圧力角 (半径方向と接触法線のなす角)。自己ロック条件 tan(ψ) < μ
CAM_R_HI = 14.0           # 最大幅ネックに接するときのカム半径
CAM_T = 20.0              # カム厚 (Y方向) = ネック側面との接触長さ
CAM_CONTACT_DEPTH = 18.0  # 公称幅のときの接触点の深さ (天井下面 Z=0 から)。角R+3 以上
NECK_TOP_Z = -1.0         # 吊った状態のネック上端 (天井に当てて差し込み、手を離すと少し下がる想定)
CAM_OPEN_EXTRA = 2.0      # 差し込み時に開ける余裕 (最大幅 + この値 まで開く)
CAM_SPIRAL_MARGIN_DEG = 16.0  # らせん面の両端に足す角度 (端のRで接触域が欠けない分)
CAM_HUB_R = 7.0           # カム軸まわりのボス半径
CAM_LUG_L = 9.0           # ストッパー用の突起の長さ (ボスから)
CAM_LUG_W = 6.5           # ストッパー用の突起の幅
CAM_LUG_ANGLE = None      # 突起の向き [度] (None = らせん面の可動範囲と反対側の空き角の中央に自動配置)
CAM_STOP_GAP_DEG = 1.0    # 突起とストッパーの角度すき間
CAM_STOP_R_IN = CAM_HUB_R + 3.0   # ストッパーの内端半径 (ボス・ナットを避ける)
CAM_LEADIN = 4.0          # カム前面の差し込みガイド面取り (45°)
CAM_EDGE_R = 3.0          # カム外形の角R
CAM_MATERIAL = "TPU 95A"  # カム材質 (摩擦係数 MU_CAM の前提)
CAM_DENSITY = 1.21        # g/cm3

# --- カム軸 (片持ちボルト: 背板裏から通し、背板前面でナット締め)
PIVOT_D = 4.0             # M4
PIVOT_HOLE_D = 4.4        # 背板の穴
PIVOT_BORE_D = 4.5        # カムの軸穴 (回転すき間)
PIVOT_HEAD_D = 7.0        # ボルト頭径 (M4 キャップ)
PIVOT_HEAD_H = 4.0        # ボルト頭高さ
PIVOT_NUT_H = 3.2         # M4 ナット高さ
PIVOT_WASHER_T = 0.8      # M4 平ワッシャー厚
PIVOT_NYLOC_H = 5.0       # M4 ナイロンナット高さ
PIVOT_LEN = 35.0          # ボルト長さ (首下)

# --- 摩擦係数 (ロック判定用の想定値)
MU_CAM = 0.6              # TPU 95A 対 樹脂筐体
MU_CAM_PLA = 0.25         # (参考) PLA カム
LOCK_SF = 2.0             # ロック安全率の要求値

# --- 本体 (ヨーク)
PAD_T = 0.5               # 背板パッド (TPU/フェルト) の逃げ
BACK_T = 7.0              # 背板の厚み (パッド逃げを除く)
FRONT_Y = INST_T_MAX      # 本体の前面 Y (= 最大厚みのネック前面と揃える)
SLOT_CLEAR = 1.0          # 最大幅ネックと差し込み口の片側すき間
CAVITY_CLEAR = 1.5        # カムの可動範囲とカム室のすき間
WALL = 6.0                # 外壁 (>= MIN_WALL, 前面R が両側に付く厚さ)
FLOOR_T = 8.0             # カム室の床 (差し込み口両脇の「足」)
BODY_CORNER_R = 10.0      # 正面シルエットの外角R
FRONT_EDGE_R = MIN_FILLET # 前面まわりの稜線R (外壁の両側から掛かるので <= WALL/2)
BACK_EDGE_CHAMFER = 0.8   # 背面(ベッド側)の稜線は面取り (オーバーハング回避)
SLOT_MOUTH_R = 4.0        # 差し込み口の角R (ガイド)
OPENING_CORNER_R = 4.0    # 開口の内角R

# --- 吊り (天井ブリッジ内に吊り穴×2。フック用のポケットで穴の前後を逃がす)
HANGER_Y = INST_T_NOM / 2.0 + 1.0   # 吊り穴の Y (ネック重心より 1mm 手前 → 背板側へ軽く寄りかかる)
HANGER_T = 6.0                      # 吊り穴を囲むウェブの厚み (Y) = 吊り穴の長さ
HANGER_UNDER = 3.0                  # 吊り穴下端 と 天井ブリッジ下面 の肉
HANGER_BRIDGE = 4.0                 # 吊り穴上端 と 天井上面 の肉
HOOK_POCKET_W = 8.0                 # フック用ポケットの幅 (X)
HOOK_POCKET_REACH = 12.5            # ウェブ中心からポケット奥までの距離 (Y) ≧ 下フック外半径
HOOK_POCKET_FLOOR = 3.0             # ポケット底 と ブリッジ下面 の肉

# =============================================================================
# 7. 派生値 (編集不要)
# =============================================================================
TAN_PSI = math.tan(math.radians(CAM_PSI_DEG))
COS_PSI = math.cos(math.radians(CAM_PSI_DEG))
SIN_PSI = math.sin(math.radians(CAM_PSI_DEG))
W_MIN = INST_TOP_W - INST_TOP_W_TOL
W_MAX = INST_TOP_W + INST_TOP_W_TOL
W_LO = W_MIN - 1.0                    # カムの閉じ側ストッパー (待機位置) に対応する幅
W_HI = W_MAX + 1.0
W_OPEN = W_MAX + CAM_OPEN_EXTRA       # 開き側ストッパー
INST_WEIGHT_N = INST_MASS_G * 9.81e-3
X_SLOT = W_MAX / 2.0 + SLOT_CLEAR     # 差し込み口の半幅
PHI_C = math.radians(180.0 - CAM_PSI_DEG)   # 右カムの接触点の方向 (軸から見て)
# 右カム軸
PIVOT_X = W_HI / 2.0 + CAM_R_HI * COS_PSI


def cam_r(w):
    """幅 w のネックに接するときのカム半径"""
    return (PIVOT_X - w / 2.0) / COS_PSI


PIVOT_Z = -CAM_CONTACT_DEPTH - cam_r(INST_TOP_W) * SIN_PSI


def cam_delta(w):
    """幅 w に接するときのカム回転角 [rad] (反時計回り = 閉じる向き, W_HI で 0)"""
    return math.log(cam_r(w) / CAM_R_HI) / TAN_PSI


def contact_point(w):
    """右カムの接触点 (x, z)"""
    r = cam_r(w)
    return PIVOT_X - r * COS_PSI, PIVOT_Z + r * SIN_PSI


DELTA_REST = cam_delta(W_LO)
DELTA_OPEN = cam_delta(W_OPEN)
Y_BACK_IN = -PAD_T
Y_BACK_OUT = -PAD_T - BACK_T
CAM_Y0 = Y_BACK_IN + PIVOT_NUT_H + PIVOT_WASHER_T + 0.2   # カム背面
CAM_Y1 = CAM_Y0 + CAM_T
HANGER_HOLE_R = HANG_HOLE_D / 2.0
HANGER_HOLE_Z = HANGER_UNDER + HANGER_HOLE_R
HANGER_TOP_Z = HANGER_HOLE_Z + HANGER_HOLE_R + HANGER_BRIDGE
HANG_HOLE_XS = [(i - (HANG_HOLE_COUNT - 1) / 2.0) * HANG_HOLE_PITCH for i in range(HANG_HOLE_COUNT)]


def _lug_angle():
    m = math.radians(CAM_SPIRAL_MARGIN_DEG)
    ta = PHI_C - DELTA_REST - m
    tb = PHI_C - DELTA_OPEN + m
    free0 = tb + DELTA_REST - 2 * math.pi     # らせん扇形が掃く範囲の外 (空き角) の始まり
    free1 = ta + DELTA_OPEN
    return math.degrees((free0 + free1) / 2.0 - (DELTA_REST + DELTA_OPEN) / 2.0)


LUG_ANGLE = _lug_angle() if CAM_LUG_ANGLE is None else CAM_LUG_ANGLE
