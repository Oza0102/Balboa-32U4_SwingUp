"""SwingupFloorStart の結果（SwingupFloorStart_*.txt）から、Kt/Ra を求める。

記録の作り方：ボタン B で出た記録を、1回ごとに SwingupFloorStart_000〇.txt として、
            このファイルと同じフォルダに保存する。

記録した電圧をモデルに入れて動きを計算し、実測に合うように Kt/Ra を決める。
Ke と V0 は MotorIdent の結果に固定する。
モデルが完全なら、車体の角度と車輪の回転のどちらに合わせても同じ値になるはずなので、
別々に当てはめて比べる。
"""
import numpy as np
import matplotlib.pyplot as plt
from scipy.optimize import minimize_scalar
import glob
import os

# 02・03 と同じ値
m1 = 0.04      # 車輪2輪の合計質量 [kg]
m2 = 0.288     # 車体質量 [kg]
I1 = 4.8e-5    # 車輪2輪の合計慣性 [kg m^2]（暫定値）
I2 = 2.2e-4    # 車体の重心まわり慣性 [kg m^2]（振り子法）
s = 0.0165     # 車軸から車体重心まで [m]
r = 0.04       # 車輪半径 [m]
g = 9.81

KE, V0 = 0.351, 0.73                          # MotorIdent の結果 [V s/rad]、[V]
KE_CATALOG, KTRA_CATALOG = 0.264, 0.194 / 3.75
CPR = 1778.0                                  # 車輪1回転あたりのエンコーダのカウント
TH0 = np.radians(-27.0)                       # 寝た状態の角度（これより下がらない）
T_FIT = 0.3                                   # 当てはめに使う時間 [s]（車体が浮いて床に戻るまでを含む）
DT_LOG = 0.01                                 # 記録の間隔 [s]
DT_CTRL = 0.005                               # 電圧を変える間隔 [s]
N_SUB = 10                                    # 電圧を変える間隔を何分割して計算するか

folder = os.path.dirname(os.path.abspath(__file__))


def load(path):
    """1回分の記録を読み、時刻 [s]、車体の角度 [deg]、車輪の回転 [deg]（左右平均）、モータの電圧 [V] を返す"""
    rows = []
    with open(path, encoding="utf-8") as fp:
        for line in fp:
            if line.startswith("# battery_mV="):
                batt0 = float(line.split("=")[1]) / 1000
            elif line[0].isdigit():
                rows.append([float(v) for v in line.split(",")])
    t, th, cl, cr, volt, vbatt = np.array(rows).T
    # 実機は開始時の電池電圧でデューティを決めるので、電池電圧が下がった分だけ実際の電圧も下がる
    duty = np.trunc(np.clip(volt / batt0, -1, 1) * 300) / 300
    return t, th, (cl + cr) / 2 * 360 / CPR, duty * vbatt


def simulate(t, volt, ktra, ke=KE, v0=V0, t_end=T_FIT):
    """寝た状態から電圧を入れたときの [車体の角度, 車輪の回転] [deg] を、記録と同じ間隔で返す"""
    x, th, dx, dth = 0.0, TH0, 0.0, 0.0
    h = DT_CTRL / N_SUB
    out = [[np.degrees(th), 0.0]]
    for k in range(int(round(t_end / DT_CTRL))):
        v = np.interp(k * DT_CTRL, t, volt)
        for _ in range(N_SUB):
            w = dx / r + dth                                         # 車体に対する車輪の角速度
            tau = 2 * ktra * (v - ke * w - v0 * np.tanh(w / 0.5))    # 2輪合計のトルク（sgn を滑らかにしたもの）
            m11, m12, m22 = m1 + m2 + I1 / r**2, -m2 * s * np.sin(th), I2 + m2 * s**2
            b1 = m2 * s * np.cos(th) * dth**2 + tau / r
            b2 = -m2 * g * s * np.cos(th) + tau
            det = m11 * m22 - m12**2
            ddx, ddth = (m22 * b1 - m12 * b2) / det, (m11 * b2 - m12 * b1) / det
            if th <= TH0 and ddth <= 0:                              # 床に着いたままのとき
                dth, ddth, ddx = 0.0, 0.0, b1 / m11
            dx, dth = dx + h * ddx, dth + h * ddth
            x, th = x + h * dx, th + h * dth
            if th < TH0:                                             # 床に戻ったら止まる
                th, dth = TH0, max(dth, 0.0)
        if (k + 1) % round(DT_LOG / DT_CTRL) == 0:
            out.append([np.degrees(th), np.degrees(x / r + th - TH0)])
    return np.array(out)


def rms(runs, ktra, **kw):
    """全部の回をまとめた誤差の二乗平均 [車体の角度, 車輪の回転] [deg]"""
    err = []
    for t, th, wheel, volt in runs:
        sim = simulate(t, volt, ktra, **kw)
        err.append(sim - np.column_stack([th, wheel])[:len(sim)])
    return np.sqrt(np.mean(np.concatenate(err)**2, axis=0))


def fit(runs, col):
    """col = 0 なら車体の角度、1 なら車輪の回転に合うように Kt/Ra を決める"""
    return minimize_scalar(lambda k: rms(runs, k)[col], bounds=(0.005, 0.08),
                           method="bounded", options={"xatol": 1e-5}).x


# ---------------------------------------------------------------------
# 当てはめ
# ---------------------------------------------------------------------
runs = [load(p) for p in sorted(glob.glob(os.path.join(folder, "SwingupFloorStart_*.txt")))]
print(f"=== 実測（{len(runs)} 回）===")
for i, (t, th, wheel, volt) in enumerate(runs):
    print(f"  {i + 1} 回目: 車体の角度の最大 {th.max():.1f} deg（t = {t[th.argmax()]:.2f} s）")

print(f"=== Kt/Ra の当てはめ（0 ～ {T_FIT} s、Ke = {KE}、V0 = {V0}）===")
k_fit = [fit(runs, 0), fit(runs, 1)]
for col, name in ((0, "車体の角度に合わせる"), (1, "車輪の回転に合わせる")):
    k = k_fit[col]
    each = [fit([run], col) for run in runs]
    e = rms(runs, k)
    print(f"  {name}: Kt/Ra = {k:.4f} N m/V（カタログの {k / KTRA_CATALOG:.2f} 倍、"
          f"1回ごとでは {min(each):.4f} ～ {max(each):.4f}）")
    print(f"    誤差（二乗平均） 車体 {e[0]:.1f} deg、車輪 {e[1]:.1f} deg")

t, _, _, volt = runs[0]
catalog = dict(ktra=KTRA_CATALOG, ke=KE_CATALOG, v0=0.0)
e = rms(runs, **catalog)
print("=== カタログ値のまま計算した場合 ===")
print(f"  誤差（二乗平均） 車体 {e[0]:.1f} deg、車輪 {e[1]:.1f} deg")
print(f"  車体の角度の最大 {simulate(t, volt, **catalog)[:, 0].max():.1f} deg（1回目の電圧を入れたとき）")

# ---------------------------------------------------------------------
# グラフ（モデルには1回目の電圧を入れる）
# ---------------------------------------------------------------------
models = [(f"fit to body (Kt/Ra = {k_fit[0]:.4f})", "C0", "-", dict(ktra=k_fit[0])),
          (f"fit to wheel (Kt/Ra = {k_fit[1]:.4f})", "C1", "-", dict(ktra=k_fit[1])),
          ("catalog", "C3", "--", catalog)]
n = int(round(T_FIT / DT_LOG)) + 1
fig, ax = plt.subplots(1, 2, figsize=(11, 4))
for col, (a, title) in enumerate(zip(ax, ("body angle [deg]", "wheel rotation relative to body [deg]"))):
    for i, run in enumerate(runs):
        a.plot(run[0][:n], run[1 + col][:n], "o", color="gray", ms=3, label="measured (3 runs)" if i == 0 else None)
    for label, color, style, kw in models:
        a.plot(t[:n], simulate(t, volt, **kw)[:, col], style, color=color, label=label)
    a.set_xlabel("t [s]")
    a.set_title(title)
ax[0].legend()
plt.tight_layout()
plt.show()
