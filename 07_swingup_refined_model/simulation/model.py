"""Balboa 32U4 の詳しいモデル（2 次元）。タイヤの滑り・浮き上がり、先端と床の接触、ギアの遊びとねじれ、左右の差を含む。

座標   x, z : 車軸の位置 [m]（x は寝た状態で車体の先端がある側が +、z は上が +、床が 0）
       th   : 基板の角度 [rad]（水平から反時計回りが +）
       psi  : 車輪の角度 [rad]（+x へ転がる向きが +）。滑らなければ dx = r*dpsi
状態   X = [x, z, th, psi, dx, dz, dth, dpsi]
入力   V : 1 輪あたりのモータ電圧 [V]

ギアの遊びとねじれ（K_gear > 0 のときだけ使う。0 なら、モータと車輪は遊びなしで固くつながる）
       状態の後ろに、モータ側の角度 qm と角速度 wm を加える（車輪軸に換算、車体基準）。
       ずれ d = qm - (psi + th) が遊びの半分 gap/2 を超えた分だけ、ばねとダンパでトルクが伝わる。
       摩擦は車輪側にかかるとした（BacklashTest で、モータ側の摩擦では説明できなかったため）。
       エンコーダはモータの軸に付いているので、測っているのは qm。

左右の差と車体の曲がり（lr = True のときだけ使う。K_gear > 0 が必要）
       左右の車輪とモータを別々に動かす。状態の後ろに「左右の差の半分（左が +）」を加える。
       qd, wd : モータ側の角度と角速度の差の半分（左のモータは qm + qd、右は qm - qd）
       dl, ddl : 車輪の角度と角速度の差の半分（左の車輪は psi + dl、右は psi - dl）
       車体の向き（上から見て右回りが +）は 2*r*dl/b_track。左右の差を通しては滑らないとした。
       曲がりは小さいとして、曲がりが前後の動き（x、th）に与える影響は入れていない。

床の垂直抗力 N は、硬いばねとダンパで計算する（離れたら 0）。
床の水平力 F は、接地モード sigma で決める。
       sigma = 0  転がり : ddx = r*ddpsi となる F を、運動方程式と一緒に解く
       sigma = ±1 滑り   : F = sigma*mu*N（sigma は滑りと逆向きの符号）
"""
from dataclasses import dataclass
import numpy as np


@dataclass
class Params:
    """初期値は、06 で軌道を計画したときの値。記録に合わせ直した値は simulate.py にある"""
    m2: float = 0.288                             # 車体の質量（電池込み・車輪なし）[kg]
    s: float = 0.0175 / np.cos(np.radians(10))    # 車軸から重心まで [m]
    alpha: float = np.radians(10.0)               # 重心の向きのずれ [rad]
    I2: float = 2.3e-4                            # 車体の慣性（重心まわり）[kg m^2]
    r: float = 0.04                               # 車輪の半径 [m]
    m1: float = 0.04                              # 車輪 2 個の質量 [kg]
    I1: float = 4.5e-5                            # 車輪 2 個の慣性 [kg m^2]
    Ir: float = 0.0                               # 回転子の慣性（2 個分、車輪軸換算）[kg m^2]
    k: float = 0.0217                             # Kt/Ra（1 輪）[N m/V]
    Ke: float = 0.351                             # 逆起電力定数（1 輪）[V s/rad]
    V0: float = 0.73                              # 摩擦の電圧（起き上がり方向）[V]
    V0_rev: float = 0.73                          # 摩擦の電圧（逆向き）[V]
    w_fric: float = 0.5                           # 摩擦の符号をなめらかに切り替える幅 [rad/s]
    gap: float = 0.0                              # ギアの遊び（車輪軸換算、全幅）[rad]
    K_gear: float = 0.0                           # ギアのねじれの硬さ（2 輪合計）[N m/rad]。0：遊びもねじれもなし
    C_gear: float = 0.0                           # ねじれの減衰（2 輪合計）[N m s/rad]
    # 左右の差（lr = True のときだけ使う）。摩擦の電圧は、左が V0 + dV0、右が V0 - dV0
    lr: bool = False
    dV0: float = 0.0                              # 起き上がり方向の、左右の差の半分 [V]
    dV0_rev: float = 0.0                          # 逆向きの、左右の差の半分 [V]
    b_track: float = 0.11                         # 左右の車輪の間隔 [m]（見積もり。未測定）
    Iz: float = 5.0e-4                            # 全体の、縦軸まわりの慣性 [kg m^2]（形からの見積もり）
    g: float = 9.81
    mu: float = 1.0                               # タイヤと床の摩擦係数（未測定）
    # 車体の先端（基板に沿って 7.71 cm 先に半径 5 mm の球）
    L_tip: float = 0.0771
    r_tip: float = 0.005
    mu_tip: float = 0.3                           # 先端と床の摩擦係数（未測定）
    # 床の硬さ（タイヤと先端で別々。計算用の値で、実測ではない）
    k_tire: float = 3.0e4                         # [N/m]（体重で約 0.1 mm 沈む硬さ）
    c_tire: float = 140.0                         # [N s/m]
    k_tip: float = 3.0e4
    c_tip: float = 60.0
    th0: float = np.radians(-27.0)                # 寝た角度 [rad]


def friction_torque(w_rel, p, side=0):
    """2 輪合計のギアの摩擦トルク [N m]。side = 1：左、-1：右の摩擦の電圧を使う（それでも 2 輪分の値）"""
    V0 = p.V0 + side * p.dV0 if w_rel > 0 else p.V0_rev + side * p.dV0_rev
    return 2 * p.k * V0 * np.tanh(w_rel / p.w_fric)


def motor_torque(V, w_rel, p):
    """2 輪合計のモータトルク（摩擦を引いた後）[N m]"""
    return 2 * p.k * (V - p.Ke * w_rel) - friction_torque(w_rel, p)


def gear_torque(X, p, side=0):
    """遊びとねじれを通して、モータ側から車輪側へ伝わるトルク [N m]。side = 1：左、-1：右のずれを使う（それでも 2 輪分の値）"""
    d, rate = X[8] - X[2] - X[3], X[9] - X[6] - X[7]
    if side:
        d, rate = d + side * (X[10] - X[12]), rate + side * (X[11] - X[13])
    e = abs(d) - p.gap / 2
    if e <= 0:
        return 0.0                            # 歯が離れている
    side = 1.0 if d > 0 else -1.0
    # ダンパは、歯が当たった瞬間にトルクが跳ばないよう、0.002 rad 食い込むまでに徐々に効かせる
    t = side * p.K_gear * e + p.C_gear * rate * min(1.0, e / 0.002)
    return t if t * side > 0 else 0.0         # 歯は押すだけで、引っ張らない


def tire_normal(X, p):
    """タイヤの垂直抗力 [N]"""
    depth = p.r - X[1]
    return max(0.0, p.k_tire * depth - p.c_tire * X[5]) if depth > 0 else 0.0


def tip_force(X, p):
    """先端が床から受ける力（水平、垂直）[N]"""
    _, z, th, _, dx, dz, dth, _ = X[:8]
    depth = -(z + p.L_tip * np.sin(th) - p.r_tip)
    if depth <= 0:
        return 0.0, 0.0
    Nt = max(0.0, p.k_tip * depth - p.c_tip * (dz + p.L_tip * np.cos(th) * dth))
    v = dx + dth * (p.r_tip - p.L_tip * np.sin(th))
    return -p.mu_tip * Nt * np.tanh(v / 0.01), Nt


def solve_accel(X, V, p, sigma, u=0.0):
    """(ddx, ddz, ddth, ddpsi, F, N, dwm, dwd, dddl) を求める。sigma = 0：転がり、±1：滑り。

    dwm はモータ側の角加速度、dwd と dddl は左右の差（モータ側、車輪側）の角加速度。
    u は左右の合わせ込みの電圧：左に V - u、右に V + u をかける（lr = True のときだけ効く）
    """
    _, _, th, _, _, _, dth, dpsi = X[:8]
    sn, cs = np.sin(th + p.alpha), np.cos(th + p.alpha)
    m, ms = p.m1 + p.m2, p.m2 * p.s
    J = p.I2 + p.m2 * p.s**2
    dwd = dddl = 0.0
    if p.lr:                                  # 左右を別々に計算し、和を車体と車輪に、差を曲がりに使う（トルクの関数は 2 輪分の値を返すので半分にする）
        each, dw = [], []
        for i in (1, -1):
            t = gear_torque(X, p, i)
            each.append((t - friction_torque(dpsi + dth + i * X[13], p, i)) / 2)
            dw.append((2 * p.k * (V - i * u - p.Ke * (X[9] + i * X[11])) - t) / p.Ir)
        tau, Ir, dwm, dwd = each[0] + each[1], 0.0, (dw[0] + dw[1]) / 2, (dw[0] - dw[1]) / 2
        dddl = (each[0] - each[1]) / (p.I1 + 4 * p.Iz * (p.r / p.b_track)**2)
    elif p.K_gear > 0:                        # 回転子は別に動き、車体と車輪には伝わったトルクだけがかかる
        t = gear_torque(X, p)
        dwm = (2 * p.k * (V - p.Ke * X[9]) - t) / p.Ir
        tau, Ir = t - friction_torque(dpsi + dth, p), 0.0
    else:
        tau, Ir, dwm = motor_torque(V, dpsi + dth, p), p.Ir, 0.0
    N = tire_normal(X, p)
    Ft, Nt = tip_force(X, p)
    Q_tip = p.L_tip * np.cos(th) * Nt - (p.L_tip * np.sin(th) - p.r_tip) * Ft
    #        ddx       ddz      ddth       ddpsi         F
    A = [[m,        0.0,     -ms * sn,  0.0,         -1.0],   # 水平方向（全体）
         [0.0,      m,       ms * cs,   0.0,          0.0],   # 垂直方向（全体）
         [-ms * sn, ms * cs, J + Ir,    Ir,           0.0],   # 車体の回転（車軸まわり）
         [0.0,      0.0,     Ir,        p.I1 + Ir,    p.r],   # 車輪の回転
         [1.0, 0.0, 0.0, -p.r, 0.0] if sigma == 0 else [0.0, 0.0, 0.0, 0.0, 1.0]]
    b = [ms * cs * dth**2 + Ft,
         ms * sn * dth**2 - m * p.g + N + Nt,
         -ms * p.g * cs + tau + Q_tip,
         tau,
         sigma * p.mu * N]
    return np.append(np.linalg.solve(np.array(A), np.array(b)), [N, dwm, dwd, dddl])


def rest_state(p):
    """寝て静止した状態（タイヤと先端が、体重で少し沈んで釣り合う位置）"""
    m, ms = p.m1 + p.m2, p.m2 * p.s
    Nt = ms * np.cos(p.th0 + p.alpha) / (p.L_tip * np.cos(p.th0)) * p.g
    z = p.r - (m * p.g - Nt) / p.k_tire
    th = np.arcsin((p.r_tip - z - Nt / p.k_tip) / p.L_tip)
    X = np.array([0, z, th, 0, 0, 0, 0, 0], float)
    if p.K_gear > 0:
        X = np.append(X, [th, 0.0])           # モータは遊びの真ん中から始める
    return np.append(X, np.zeros(4)) if p.lr else X


def encoder_angle(X, p):
    """エンコーダが測る角度 [rad]（モータ軸の回転を車輪軸に換算。車体基準）"""
    return X[8] if p.K_gear > 0 else X[2] + X[3]


def encoder_lr(X, p):
    """左右それぞれのエンコーダの角度 [rad]"""
    a, d = encoder_angle(X, p), X[10] if p.lr else 0.0
    return a + d, a - d


def yaw_angle(X, p):
    """車体の向き [rad]（上から見て右回りが +）"""
    return 2 * p.r * X[12] / p.b_track if p.lr else 0.0


def slip_speed(X, p):
    """接地点でのタイヤの滑り速度 [m/s]（0 なら転がっている）"""
    return X[4] - p.r * X[7]


def _rk4(X, V, h, p, sigma, u=0.0):
    def f(Y):
        a = solve_accel(Y, V, p, sigma, u)
        if p.lr:
            return np.concatenate([Y[4:8], a[:4], [Y[9], a[6], Y[11], a[7], Y[13], a[8]]])
        d = np.concatenate([Y[4:8], a[:4]])
        return np.append(d, [Y[9], a[6]]) if p.K_gear > 0 else d
    k1 = f(X); k2 = f(X + h/2*k1); k3 = f(X + h/2*k2); k4 = f(X + h*k3)
    return X + h/6*(k1 + 2*k2 + 2*k3 + k4)


def step(X, V, h, p, sigma, u=0.0):
    """h 秒進める。戻り値は（次の状態、次の接地モード sigma）。u は左右の合わせ込みの電圧（solve_accel と同じ）"""
    if sigma == 0:
        F, N = solve_accel(X, V, p, 0, u)[4:6]
        if abs(F) <= p.mu * N:
            return _rk4(X, V, h, p, 0, u), 0
        sigma = 1 if F > 0 else -1            # 転がるのに必要な力が足りない → 滑り始める
    Y = _rk4(X, V, h, p, sigma, u)
    v1 = slip_speed(Y, p)
    if v1 * sigma <= 0:                       # まだ滑っている（F と滑りは逆向き）
        return Y, sigma
    v0 = slip_speed(X, p)                     # 滑りが 0 を横切った → そこまで進めて転がりに戻す
    frac = v0 / (v0 - v1)
    Y = _rk4(X, V, h * frac, p, sigma, u)
    Y[7] = Y[4] / p.r
    return _rk4(Y, V, h * (1 - frac), p, 0, u), 0


def energy(X, p):
    """力学的エネルギー [J]（床のばねは含まない。ギアのねじれは含む）"""
    _, z, th, psi, dx, dz, dth, dpsi = X[:8]
    sn, cs, ms = np.sin(th + p.alpha), np.cos(th + p.alpha), p.m2 * p.s
    T = (0.5 * (p.m1 + p.m2) * (dx**2 + dz**2) + 0.5 * p.I1 * dpsi**2 + ms * dth * (cs * dz - sn * dx)
         + 0.5 * (p.I2 + ms * p.s) * dth**2 + 0.5 * p.Ir * (X[9] if p.K_gear > 0 else dpsi + dth)**2)
    stretch = lambda d: max(0.0, abs(d) - p.gap / 2)**2
    if p.lr:                                  # 左右の差の運動（モータ、車輪と車体の曲がり）と、左右それぞれのねじれ
        T += 0.5 * p.Ir * X[11]**2 + 0.5 * (p.I1 + 4 * p.Iz * (p.r / p.b_track)**2) * X[13]**2
        T += 0.25 * p.K_gear * sum(stretch(X[8] - th - psi + i * (X[10] - X[12])) for i in (1, -1))
    elif p.K_gear > 0:
        T += 0.5 * p.K_gear * stretch(X[8] - th - psi)
    return T + (p.m1 + p.m2) * p.g * z + ms * p.g * sn
