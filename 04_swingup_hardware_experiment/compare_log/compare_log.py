
"""実機の記録（log.csv）と、計画した軌道（swingup_direct.csv）を重ねて表示する。

log.csv の作り方：シリアルモニタに出た「# battery_mV=…」から最後の行までをコピーし、
               log.csv という名前で、このファイルと同じフォルダに保存する。
"""
import numpy as np
import matplotlib.pyplot as plt
import os

r = 0.04          # 車輪半径 [m]
CPR = 1778.0      # ホイール1回転あたりのカウント

folder = os.path.dirname(os.path.abspath(__file__))
plan = np.loadtxt(os.path.join(folder, "swingup_direct.csv"), delimiter=",", skiprows=1)
log = np.loadtxt(os.path.join(folder, "log.csv"), delimiter=",", comments="#", skiprows=2)

t_plan, x_plan, th_plan = plan[:, 0], plan[:, 1], plan[:, 2]
t_log, th_log_deg, counts, volt = log[:, 0], log[:, 1], log[:, 2], log[:, 3]

# エンコーダは「車体に対する車輪の回転角」を測っているので、車体の回転分を引いて位置にする
#   x = r * (車輪の相対角 - (θ - θ0))
th_log = np.radians(th_log_deg)
x_log = r * (counts * 2 * np.pi / CPR - (th_log - th_log[0]))

fig, ax = plt.subplots(1, 3, figsize=(13, 4))
ax[0].plot(t_plan, np.degrees(th_plan), "--", label="plan")
ax[0].plot(t_log, th_log_deg, label="robot")
ax[0].axhline(90, color="gray", linewidth=0.8)
ax[0].set_title("theta [deg]")

ax[1].plot(t_plan, x_plan, "--", label="plan")
ax[1].plot(t_log, x_log, label="robot")
ax[1].set_title("x [m]")

ax[2].plot(t_log, volt)
ax[2].set_title("motor voltage command [V]")

for a in ax:
    a.axvline(t_plan[-1], color="gray", linewidth=0.8)   # 軌道の終わり（ここでモータを止めている）
    a.set_xlabel("t [s]")
ax[0].legend()
plt.tight_layout()
fig.savefig(os.path.join(folder, "compare_log.png"))
plt.show()
