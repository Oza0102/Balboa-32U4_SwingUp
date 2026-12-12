"""MotorIdent の結果（motor_log.txt）から、モータの特性を求める。

motor_log.txt の作り方：B ボタンでシリアルモニタに出た内容を、「# vbatt_idle_mV=…」から
                     「[end]」まで全部コピーして、このファイルと同じフォルダに保存する。

求めるもの（1輪あたり、ホイール軸換算）
  V0     : 回り続けるのに必要な最低限の電圧（摩擦の分）[V]
  Ke_eff : 回転速度に比例して必要になる電圧の係数 [V s/rad]（カタログ値から求めた Ke = 0.264）
  T      : 回り始めの時定数 [s]
  J_w    : 車輪側から見た慣性モーメント [kg m^2]（T と Ke_eff とカタログの Kt/Ra から推定）
"""
import numpy as np
import matplotlib.pyplot as plt
from scipy.optimize import curve_fit
import os

CPR = 1778.0
Ra, Kt, Ke_catalog = 3.75, 0.194, 0.264      # カタログ値（ホイール軸換算、1輪あたり）

# ---------------------------------------------------------------------
# ファイルを区切りごとに読み込む
# ---------------------------------------------------------------------
folder = os.path.dirname(os.path.abspath(__file__))
sections = {}
current = None
with open(os.path.join(folder, "motor_log.txt"), encoding="utf-8") as fp:
    for line in fp:
        line = line.strip()
        if line.startswith("[") and line.endswith("]"):
            current = line[1:-1]
            sections[current] = []
        elif current and line and (line[0].isdigit() or line[0] == "-"):
            sections[current].append([float(v) for v in line.split(",")])

brk = np.array(sections["breakaway"])
std = np.array(sections["steady"])
stp = np.array(sections["step"])

# ---------------------------------------------------------------------
# 1. 動き出し
# ---------------------------------------------------------------------
print("=== 1. 動き出し（静止摩擦）===")
for d, dL, dR, vb in brk:
    for name, duty in (("左", dL), ("右", dR)):
        if duty < 0:
            print(f"  向き {d:+.0f} {name}: 動かなかった")
        else:
            print(f"  向き {d:+.0f} {name}: デューティ {duty:.1f} %  → 電圧 {duty / 100 * vb / 1000:.2f} V")

# ---------------------------------------------------------------------
# 2. 定常：V = V0 + Ke_eff * ω を、向き・左右ごとに直線で当てはめる
# ---------------------------------------------------------------------
print("\n=== 2. 定常（電圧と回転速度の関係）===")
duty, vb, wL, wR = std.T
V = duty / 100 * vb / 1000            # 実際にかかった電圧（回している最中の電池電圧で計算）
fit = {}
for sign in (1, -1):
    for name, w in (("左", wL), ("右", wR)):
        m = (np.sign(duty) == sign) & (np.abs(w) > 0.5)   # 回っていた点だけ使う
        if m.sum() < 2:
            print(f"  向き {sign:+d} {name}: 回った点が少なすぎて求められません")
            continue
        Ke_eff, V0 = np.polyfit(np.abs(w[m]), np.abs(V[m]), 1)
        fit[(sign, name)] = (V0, Ke_eff)
        print(f"  向き {sign:+d} {name}: V0 = {V0:.2f} V,  Ke_eff = {Ke_eff:.3f} V s/rad"
              f"（カタログ {Ke_catalog}）")

V0_mean = np.mean([v[0] for v in fit.values()])
Ke_mean = np.mean([v[1] for v in fit.values()])
print(f"  平均: V0 = {V0_mean:.2f} V,  Ke_eff = {Ke_mean:.3f} V s/rad")
print(f"  → 摩擦トルク（カタログの Kt/Ra で換算）: 1輪 {V0_mean * Kt / Ra:.4f} N m、"
      f"2輪 {2 * V0_mean * Kt / Ra:.4f} N m")

# ---------------------------------------------------------------------
# 3. ステップ応答：ω(t) = ω_ss (1 - exp(-t/T)) を当てはめる
# ---------------------------------------------------------------------
print("\n=== 3. ステップ応答（回り始めの速さ）===")
t, cL, cR = stp.T
dt = t[1] - t[0]


def first_order(tt, w_ss, T):
    """速度：ω(t) = ω_ss (1 - exp(-t/T))"""
    return w_ss * (1 - np.exp(-tt / T))


def first_order_angle(tt, w_ss, T):
    """上の速度を積分した回転角（カウントはこちらと比べる。微分するより雑音に強い）"""
    return w_ss * (tt - T * (1 - np.exp(-tt / T)))


step_res = {}
for name, label, c in (("左", "left", cL), ("右", "right", cR)):
    phi = c * 2 * np.pi / CPR
    w = np.gradient(phi, dt)                 # グラフ表示用
    (w_ss, T), _ = curve_fit(first_order_angle, t, phi, p0=[w.max(), 0.05])
    J_w = T * Kt * Ke_mean / Ra
    step_res[label] = (t, w, w_ss, T)
    print(f"  {name}: 時定数 T = {T * 1000:.1f} ms,  最終速度 {w_ss:.1f} rad/s"
          f"  → 車輪側の慣性 J_w ≈ {J_w:.2e} kg m^2")
print("  （参考：モデルの車輪の慣性 I1 は 2輪で 4.8e-5、1輪 2.4e-5 kg m^2）")

# ---------------------------------------------------------------------
# グラフ
# ---------------------------------------------------------------------
fig, ax = plt.subplots(1, 2, figsize=(11, 4))
wmax = np.abs(np.concatenate([wL, wR])).max()
ax[0].plot(wL, V, "o", label="left")
ax[0].plot(wR, V, "s", label="right", mfc="none")
ww = np.linspace(-wmax, wmax, 50)
ax[0].plot(ww, Ke_catalog * ww, "--", color="gray", label="catalog (V = 0.264 w)")
ax[0].set_xlabel("omega [rad/s]")
ax[0].set_ylabel("V [V]")
ax[0].set_title("steady: voltage vs speed")
ax[0].legend()
for label, (tt, w, w_ss, T) in step_res.items():
    ax[1].plot(tt, w, ".", label=f"{label} measured")
    ax[1].plot(tt, first_order(tt, w_ss, T), "-", label=f"{label} fit (T={T * 1000:.0f} ms)")
ax[1].set_xlabel("t [s]")
ax[1].set_ylabel("omega [rad/s]")
ax[1].set_title("step response")
ax[1].legend()
plt.tight_layout()
plt.show()
