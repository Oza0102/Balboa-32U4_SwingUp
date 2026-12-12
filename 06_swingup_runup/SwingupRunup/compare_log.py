"""実機の記録（SwingupRunup_*.txt）と、計画した軌道（swingup_v2.csv）を重ねて表示する。

記録の作り方：シリアルモニタに出た「# battery_mV=…」から最後の行までをコピーし、1回ごとに
            床なら SwingupRunup_000〇.txt、机なら SwingupRunup_OnDesk_000〇.txt として、
            このファイルと同じフォルダに保存する。

時刻の 0 は、助走が終わって起き上がりの電圧を流し始めた時点。
"""
import numpy as np
import matplotlib.pyplot as plt
import glob
import os

r = 0.04          # 車輪半径 [m]
CPR = 1778.0      # ホイール1回転あたりのカウント
T_TABLE = (0.1, 0.2, 0.3)   # 車体の角度を表示する時刻 [s]

folder = os.path.dirname(os.path.abspath(__file__))


def load(path):
    """1回分の記録を読み、「# 名前=値」の値と、[t, 車体の角度 deg, 左, 右のカウント, 電圧, 電池電圧] を返す"""
    info, rows = {}, []
    with open(path, encoding="utf-8") as fp:
        for line in fp:
            if line.startswith("#"):
                name, value = line[1:].split("=")
                info[name.strip()] = float(value)
            elif line[0].isdigit():
                rows.append([float(v) for v in line.split(",")])
    return info, np.array(rows)


# ---------------------------------------------------------------------
# 計画
# ---------------------------------------------------------------------
plan = np.loadtxt(os.path.join(folder, "..", "swingup_v2.csv"), delimiter=",", skiprows=1)
t_plan, x_plan, th_plan, v_plan = plan[:, 0], plan[:, 1], np.degrees(plan[:, 2]), plan[:, 5]
# エンコーダが測る「車体に対する車輪の回転角」に直す（机では滑って位置が分からないので、位置ではなく回転角で比べる）
wheel_plan = np.degrees(x_plan / r) + th_plan - th_plan[0]

fig, ax = plt.subplots(1, 3, figsize=(14, 4))
ax[0].plot(t_plan, th_plan, "k--", label="plan", zorder=3)
ax[1].plot(t_plan, wheel_plan, "k--", zorder=3)
ax[2].plot(t_plan, v_plan, "k--", zorder=3)

heads = "  ".join(f"{v:.1f}s" for v in T_TABLE)
print(f"車体の角度 [deg]（{heads}）")
print("  計画    : " + "  ".join(f"{np.interp(v, t_plan, th_plan):6.1f}" for v in T_TABLE)
      + f"   最大 {th_plan.max():.1f}（{t_plan[th_plan.argmax()]:.2f} s）")

# ---------------------------------------------------------------------
# 実機（床と机）
# ---------------------------------------------------------------------
for pattern, name, label, color in (("SwingupRunup_0*.txt", "床", "robot (floor)", "C0"),
                                    ("SwingupRunup_OnDesk_*.txt", "机", "robot (desk)", "C1")):
    for i, path in enumerate(sorted(glob.glob(os.path.join(folder, pattern)))):
        info, log = load(path)
        t, th, volt = log[:, 0], log[:, 1], log[:, 4]
        wheel = (log[:, 2] + log[:, 3]) / 2 * 360 / CPR
        print(f"  {name} {i + 1}回目: " + "  ".join(f"{np.interp(v, t, th):6.1f}" for v in T_TABLE)
              + f"   最大 {th.max():.1f}（{t[th.argmax()]:.2f} s）"
              + f"   助走 {info['runup_ms']:.0f} ms、切り替え時の速さ {info['v_switch_mps']:.2f} m/s")
        for a, y in zip(ax, (th, wheel, volt)):
            a.plot(t, y, color=color, linewidth=1.2, label=label if i == 0 else None)

for a, title in zip(ax, ("theta [deg]", "wheel rotation relative to body [deg]", "motor voltage command [V]")):
    a.axvline(t_plan[-1], color="gray", linewidth=0.8)   # 軌道の終わり（ここでモータを止めている）
    a.set_title(title)
    a.set_xlabel("t [s]")
ax[0].legend()
plt.tight_layout()
fig.savefig(os.path.join(folder, "compare_log.png"))
plt.show()
