"""swingup_direct.csv（03 で求めた軌道）を、Arduino 用のヘッダファイル trajectory.h に変換する。

trajectory.h には次の2つを入れる。
  trajTau   ：2輪合計のホイール軸トルク τ [N m]（各区間で一定）
  trajOmega ：計画どおりに動いたときの、車体に対する車輪の角速度 ẋ/r + θ̇ [rad/s]
              （各区間の両端の平均。run_trajectory で逆起電力の補正に使う）

使い方：compare_log フォルダに CSV を置いて実行する。
        run_trajectory フォルダの中に trajectory.h ができる。
"""
import numpy as np
import os

csv_name = "swingup_direct.csv"
r = 0.04          # 車輪半径 [m]

folder = os.path.dirname(os.path.abspath(__file__))
data = np.loadtxt(os.path.join(folder, "compare_log", csv_name), delimiter=",", skiprows=1)
t = data[:, 0]
dx, dth = data[:, 3], data[:, 4]
tau = data[:-1, 5]          # 最後の行の tau は使わない（区間の数は 行数 - 1）
dt = t[1] - t[0]

omega_node = dx / r + dth                           # 各節点での車輪の相対角速度
omega = (omega_node[:-1] + omega_node[1:]) / 2      # 各区間の平均


def array_lines(name, values, fmt, per_line):
    lines = [f"const float {name}[TRAJ_N] PROGMEM = {{"]
    for i in range(0, len(values), per_line):
        lines.append("  " + ", ".join(format(v, fmt) for v in values[i:i + per_line]) + ",")
    lines.append("};")
    return lines


lines = []
lines.append(f"// {csv_name} から make_trajectory_h.py で自動生成。手で編集しないこと")
lines.append("#pragma once")
lines.append("#include <avr/pgmspace.h>")
lines.append("")
lines.append(f"const uint16_t TRAJ_N = {len(tau)};          // 区間の数")
lines.append(f"const uint16_t TRAJ_DT_US = {int(round(dt * 1e6))};    // 1区間の長さ [us]")
lines.append("")
lines.append("// 2輪合計のホイール軸トルク [N m]（各区間で一定）")
lines += array_lines("trajTau", tau, ".6f", 8)
lines.append("")
lines.append("// 計画どおりに動いたときの、車体に対する車輪の角速度 [rad/s]（逆起電力の補正に使う）")
lines += array_lines("trajOmega", omega, ".4f", 8)

out_dir = os.path.join(folder, "run_trajectory")
os.makedirs(out_dir, exist_ok=True)
path = os.path.join(out_dir, "trajectory.h")
with open(path, "w", encoding="utf-8") as fp:
    fp.write("\n".join(lines) + "\n")
print("保存しました:", path, f"（{len(tau)} 区間、dt = {dt * 1000:.1f} ms）")
