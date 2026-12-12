"""StallTorque の結果（L_Pulus_V0to5_*.txt、R_Pulus_V0to5_*.txt）から、Kt/Ra を求める。

記録の作り方：シリアルモニタに出た「[run]」から「[end]」までをコピーし、grams の列に
            スケールの値を書き込んで、このファイルと同じフォルダに保存する。

車輪が止まっている（ω = 0）ので、逆起電力の影響がなく、1輪のトルクは
    W g L = (Kt/Ra) (V - V0)
になる。電圧を上げていくときの W と V を直線で当てはめ、傾きから Kt/Ra を求める。
電圧を下げるときは、摩擦で力が残ってしまうので使わない。
"""
import numpy as np
import matplotlib.pyplot as plt
import glob
import os

L = 0.10                         # 車軸からスケールを押す点までの長さ [m]
g = 9.81
KTRA_CATALOG = 0.194 / 3.75      # カタログ値の Kt/Ra（1輪あたり、ホイール軸換算）
V_FIT = (1.5, 4.0)               # 当てはめに使う電圧の範囲 [V]
                                 # （1.5 V 未満は摩擦で力がほとんど出ない。左は 4 V より上で力が増えない）

folder = os.path.dirname(os.path.abspath(__file__))


def load(path):
    """1回分の記録を読み、上りと下りに分けて [目標の電圧, 実際の電圧, 力 g] の配列で返す"""
    up, down = [], []
    with open(path, encoding="utf-8") as fp:
        for line in fp:
            item = line.strip().split(",")
            if len(item) == 6 and item[1] in ("up", "down"):
                row = [float(item[2]), float(item[3]), float(item[5])]
                (up if item[1] == "up" else down).append(row)
    return np.array(up), np.array(down)


def fit_line(rows):
    """範囲内の点を直線で当てはめ、傾き [g/V]、切片 [g]、Kt/Ra [N m/V] を返す"""
    m = (rows[:, 0] >= V_FIT[0]) & (rows[:, 0] <= V_FIT[1])
    slope, icpt = np.polyfit(rows[m, 1], rows[m, 2], 1)
    return slope, icpt, slope * 1e-3 * g * L


# ---------------------------------------------------------------------
# 左右の車輪ごとに計算してグラフを描く
# ---------------------------------------------------------------------
fig, ax = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
for a, key, name, label in ((ax[0], "L", "左", "left"), (ax[1], "R", "右", "right")):
    runs = [load(p) for p in sorted(glob.glob(os.path.join(folder, f"{key}_Pulus_V0to5_*.txt")))]
    up = np.array([run[0] for run in runs])          # [回, 段, 列]
    down = np.array([run[1] for run in runs])

    print(f"=== {name}の車輪（{len(runs)} 回）===")
    print("  力の平均 [g]")
    print("    上げるとき:", "  ".join(f"{v:.1f}V {w:.1f}" for v, _, w in up.mean(axis=0)))
    print("    下げるとき:", "  ".join(f"{v:.1f}V {w:.1f}" for v, _, w in down.mean(axis=0)))

    each = [fit_line(run[0])[2] for run in runs]
    slope, icpt, ktra = fit_line(up.reshape(-1, 3))  # 全部の回をまとめて当てはめる
    print(f"  傾き {slope:.1f} g/V（{V_FIT[0]} ～ {V_FIT[1]} V、上げるとき）")
    print(f"  Kt/Ra = {ktra:.4f} N m/V  （カタログ {KTRA_CATALOG:.4f} の {ktra / KTRA_CATALOG:.2f} 倍、"
          f"1回ごとでは {min(each):.4f} ～ {max(each):.4f}）")

    for i, run in enumerate(runs):
        a.plot(run[0][:, 1], run[0][:, 2], "o", color="C0", ms=4, label="up" if i == 0 else None)
        a.plot(run[1][:, 1], run[1][:, 2], "s", color="C1", ms=4, mfc="none", label="down" if i == 0 else None)
    vv = np.array(V_FIT)
    a.plot(vv, slope * vv + icpt, "-", color="C0", label=f"fit (Kt/Ra = {ktra:.4f})")
    a.set_xlabel("V [V]")
    a.set_title(f"{label} wheel")
    a.legend()
ax[0].set_ylabel("force on scale [g]")
plt.tight_layout()
plt.show()
