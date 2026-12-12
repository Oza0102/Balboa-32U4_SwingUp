"""簡略モデル：タイヤは滑らない・浮かない、ギアは固い。回転子の慣性は入れる。

当てはめ（fit_simple.py、NumPy）と最適化（swingup_v5.py、CasADi）で、同じ式を使う。m に np か casadi を渡して切り替える。

状態   X = [x, th, dx, dth]（車軸の位置 [m]、基板の角度 [rad]、それぞれの速さ）
入力   V : 1 輪あたりのモータ電圧 [V]
値 p   k、V0、V0_rev、Ir : 起き上がりの記録に合わせた実効値。遊びやねじれの影響も含むので、部品ごとに測った値とは一致しない
       alpha : 重心の向きのずれ [rad]
"""
import sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'simulation'))
import simulate as S

M1, M2, I1, I2, R, KE, G = 0.04, 0.288, 4.5e-5, 2.3e-4, 0.04, 0.351, 9.81
MS = M2 * 0.0175 / np.cos(np.radians(10))         # 車体の質量 × 重心までの距離
MT, J = M1 + M2, I2 + MS**2 / M2
TH0 = np.radians(-27.0)                           # 寝た角度
K_FLOOR, C_FLOOR, EPS = 20.0, 0.05, 0.003         # 寝ているときに車体を支える床（なめらかなばねとダンパ。計算用の値）
W_FRIC = 0.3                                      # 摩擦の符号をなめらかに切り替える幅 [rad/s]
DT, SUB = S.DT_CTRL, 2                            # 制御周期 [s] と、その中の RK4 の分割数


def rates(X, V, p, m=np):
    """(dX, F, N)。F、N はタイヤが床から受ける水平力と垂直抗力 [N]"""
    th, dx, dth = X[1], X[2], X[3]
    w = dx / R + dth                              # 車輪の角速度（車体基準）
    sn, cs, sg = m.sin(th + p['alpha']), m.cos(th + p['alpha']), m.tanh(w / W_FRIC)
    V0 = (p['V0'] + p['V0_rev']) / 2 + (p['V0'] - p['V0_rev']) / 2 * sg
    tau = 2 * p['k'] * (V - KE * w - V0 * sg)
    z = (TH0 - th) / EPS
    floor = K_FLOOR * EPS * (z + m.sqrt(z**2 + 1)) / 2 - C_FLOOR * dth * (1 + m.tanh(z)) / 2
    a, b, c = MT + (I1 + p['Ir']) / R**2, -MS * sn + p['Ir'] / R, J + p['Ir']
    b1, b2 = MS * cs * dth**2 + tau / R, -MS * G * cs + tau + floor
    det = a * c - b * b
    ddx, ddth = (c * b1 - b * b2) / det, (a * b2 - b * b1) / det
    F = MT * ddx - MS * sn * ddth - MS * cs * dth**2
    N = MT * G + MS * cs * ddth - MS * sn * dth**2
    return (dx, dth, ddx, ddth), F, N


def step(X, V, p, m=np, pack=np.array):
    """制御周期 1 回分（5 ms）進める"""
    h, f = DT / SUB, lambda Y: pack(rates(Y, V, p, m)[0])
    for _ in range(SUB):
        k1 = f(X); k2 = f(X + h/2*k1); k3 = f(X + h/2*k2); k4 = f(X + h*k3)
        X = X + h/6 * (k1 + 2*k2 + 2*k3 + k4)
    return X


def with_power(p, f):
    """モータの力を f 倍にする（摩擦のトルクと慣性は変えない）"""
    return dict(p, k=p['k'] * f, V0=p['V0'] / f, V0_rev=p['V0_rev'] / f)


def runup(p, v_runup, ramp, trigger_counts, **_):
    """助走。実機と同じ判定で切り替え、（そのときの状態、助走の時間 [ms]）を返す。届かなければ状態は None"""
    X, hist = np.array([0.0, TH0, 0.0, 0.0]), []
    for n in range(121):
        hist.append(np.trunc(2 * (X[0] / R + X[1] - TH0) * S.CPR / (2 * np.pi)))
        if trigger_counts > 0:
            if n >= 4 and hist[-1] - hist[-5] <= -trigger_counts:
                return X, n * 5
        elif n % 2 == 0 and n and (np.trunc(hist[-1] / 2) - np.trunc(hist[-3] / 2)) * 2 * np.pi / S.CPR / (2 * DT) <= S.OMEGA_TRIGGER:
            return X, n * 5
        X = step(X, v_runup * (min(1.0, (n + 1) * DT / ramp) if ramp > 0 else 1.0), p)
    return None, 600


def play(p, traj, t_end=0.5, **kw):
    """助走から再生する。（起き上がりの状態の列、助走の時間 [ms]）"""
    X, ms = runup(p, **kw)
    if X is None:
        return None, ms
    X = X * [0, 1, 1, 1]
    out = [X]
    for k in range(round(t_end / DT)):
        if X[1] < 2.6:
            X = step(X, traj[k] if k < len(traj) else 0.0, p)
        out.append(X)
    return np.array(out), ms
