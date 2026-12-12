"""BodyRotTest の結果（body_log.txt）から、車体側の慣性とモータのトルク定数を求める。

body_log.txt の作り方：試験のたびにシリアルモニタに出る「[trial]」から「[end]」までを、
                    1 つのファイルに続けて貼り付けて保存する（3 回分あるのが理想）。

車輪を固定しているので、車体に対する車輪の回転 ω_rel = θ̇（車体の角速度）になる。
このときの車体の運動方程式（2輪合計）：
    J θ̈ = 2 (Kt/Ra) (V - Ke θ̇ - V0 sign(θ̇)) - m2 g s cos(θ)
未知数は J と Kt/Ra の 2 つ。重力の項 m2 g s が分かっているので、両方を区別して求められる。
"""
import numpy as np
import matplotlib.pyplot as plt
from scipy.optimize import least_squares
import os

# ---------------------------------------------------------------------
# 既知の値
# ---------------------------------------------------------------------
m2, g, s = 0.288, 9.81, 0.0165       # 車体の質量、重心距離（実測）
THETA0 = np.radians(-27.0)           # 自然に寝かせたときの車体角（実測）
CPR = 1778.0
Ke = 0.351                           # 逆起電力の係数（MotorIdent の結果、1輪あたり）
V0 = 0.73                            # 摩擦の電圧（MotorIdent の結果）
T_STEP = 0.036                       # 車輪を浮かせたときの時定数（MotorIdent の結果）
J_BODY = 3.0e-4                      # 振り子試験の車体の慣性（車軸まわり、I2 + m2 s^2）
KTRA_CATALOG = 0.194 / 3.75          # カタログ値の Kt/Ra

# ---------------------------------------------------------------------
# 読み込み
# ---------------------------------------------------------------------
folder = os.path.dirname(os.path.abspath(__file__))
trials = []
with open(os.path.join(folder, "body_log.txt"), encoding="utf-8") as fp:
    cur = None
    for line in fp:
        line = line.strip()
        if line == "[trial]":
            cur = {"rows": []}
        elif line.startswith("# volt=") and cur is not None:
            for item in line[2:].split():
                key, val = item.split("=")
                cur[key] = float(val)
        elif line == "[end]" and cur is not None:
            cur["rows"] = np.array(cur["rows"])
            trials.append(cur)
            cur = None
        elif cur is not None and line and (line[0].isdigit() or line[0] == "-"):
            cur["rows"].append([float(v) for v in line.split(",")])
print(f"試験 {len(trials)} 回分を読み込みました")

for tr in trials:
    t, cL, cR, gyro = tr["rows"].T
    # 記録の t 列は、出力時の桁あふれ（16 ビット）で約 65 ms ごとに 0 に戻っているので、
    # 記録の間隔（2 ms）から時刻を作り直す
    tr["t"] = np.arange(len(t)) * (t[1] - t[0])
    tr["theta"] = (cL + cR) / 2 * 2 * np.pi / CPR          # 寝た状態からの回転角 [rad]
    # 車輪がちゃんと固定されていたか（エンコーダとジャイロの角度が一致するか）を確認
    diff = np.abs(np.degrees(tr["theta"]) - gyro).max()
    lr = np.abs(cL - cR).max() * 360 / CPR
    print(f"  V = {tr['volt']:.1f} V: 最大 {np.degrees(tr['theta']).max():.1f}°,"
          f" エンコーダとジャイロの差 最大 {diff:.1f}°, 左右の差 最大 {lr:.1f}°")
    if diff > 5:
        print("    ※ 差が大きいので、車輪が回ってしまった可能性があります")


# ---------------------------------------------------------------------
# モデルで角度を計算する（RK4、0.5 ms 刻み）
# ---------------------------------------------------------------------
def simulate(tr, J, ktra):
    t = tr["t"]
    stop = int(tr["stop_index"])
    h = 0.0005
    sub = int(round((t[1] - t[0]) / h))
    th, w = 0.0, 0.0
    out = [0.0]

    def acc(th, w, v):
        tau = 2 * ktra * (v - Ke * w - V0 * np.tanh(w / 0.3))
        return (tau - m2 * g * s * np.cos(THETA0 + th)) / J

    for k in range(1, len(t)):
        v = tr["volt"] if (stop < 0 or k <= stop) else 0.0    # 止めた後はブレーキ（電圧 0）
        for _ in range(sub):
            k1 = (w, acc(th, w, v))
            k2 = (w + h / 2 * k1[1], acc(th + h / 2 * k1[0], w + h / 2 * k1[1], v))
            k3 = (w + h / 2 * k2[1], acc(th + h / 2 * k2[0], w + h / 2 * k2[1], v))
            k4 = (w + h * k3[1], acc(th + h * k3[0], w + h * k3[1], v))
            th += h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
            w += h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
            if th < 0:                     # 床より下には行かない
                th, w = 0.0, max(w, 0.0)
        out.append(th)
    return np.array(out)


def residual(p):
    J, ktra = np.exp(p)                  # 正の値に限るため、対数で探す
    return np.concatenate([np.degrees(simulate(tr, J, ktra) - tr["theta"]) for tr in trials])


res = least_squares(residual, np.log([1e-3, KTRA_CATALOG]))
J, ktra = np.exp(res.x)
rms = np.sqrt(np.mean(res.fun**2))

print("\n=== 結果 ===")
print(f"  車体側の慣性 J = {J:.2e} kg m^2   （当てはめの誤差 {rms:.1f}°）")
print(f"    振り子試験の車体だけの慣性        : {J_BODY:.2e}")
print(f"    → 差（モータの回転子が車体に効く分）: {J - J_BODY:.2e}")
print(f"  Kt/Ra = {ktra:.4f}  （カタログ {KTRA_CATALOG:.4f} の {ktra / KTRA_CATALOG:.2f} 倍）")
Jw = T_STEP * ktra * Ke
print(f"  この Kt/Ra で車輪を浮かせた試験を計算し直すと、車輪側の慣性 J_w = {Jw:.2e} /輪、2輪 {2 * Jw:.2e}")
print(f"  摩擦トルク（2輪）= 2 Kt/Ra V0 = {2 * ktra * V0:.4f} N m")

# ---------------------------------------------------------------------
# グラフ
# ---------------------------------------------------------------------
fig, ax = plt.subplots(figsize=(7, 4.5))
for tr in trials:
    line, = ax.plot(tr["t"], np.degrees(tr["theta"]), ".", ms=3, label=f"{tr['volt']:.1f} V measured")
    ax.plot(tr["t"], np.degrees(simulate(tr, J, ktra)), "-", color=line.get_color(),
            label=f"{tr['volt']:.1f} V fit")
ax.set_xlabel("t [s]")
ax.set_ylabel("body rotation from lying [deg]")
ax.set_title(f"J = {J:.2e} kg m^2,  Kt/Ra = {ktra:.4f}")
ax.legend()
plt.tight_layout()
plt.show()
