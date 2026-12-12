"""モデルの検算。 python check_model.py"""
import numpy as np
from model import Params, energy, solve_accel, step
import simulate as S
from simulate import DT_CTRL, TRAJ, simulate

V2 = TRAJ['v2']

ok_all = True


def check(name, value, limit, unit=''):
    global ok_all
    ok = value <= limit
    ok_all &= bool(ok)
    print(f"{'OK' if ok else 'NG'}  {name}: {value:.3g}{unit}（基準 {limit:g} 以下）")


def plan_model(X, V, p):
    """計画に使った式（06 の swingup_v2.py の dyn と同じ。滑りなし、状態は x, th, dx, dth）"""
    _, q, dx, dq = X
    qa = q + p.alpha
    w = dx / p.r + dq
    tau = 2 * p.k * (V - p.Ke * w - p.V0 * np.tanh(w / 0.5))
    Mt, J, c = p.m1 + p.m2 + p.I1 / p.r**2, p.I2 + p.m2 * p.s**2, -p.m2 * p.s * np.sin(qa)
    b1 = p.m2 * p.s * np.cos(qa) * dq**2 + tau / p.r
    b2 = -p.m2 * p.g * p.s * np.cos(qa) + tau
    det = Mt * J - c * c
    return np.array([dx, dq, (J * b1 - c * b2) / det, (Mt * b2 - c * b1) / det])


# 1. 加速度が、計画に使った式と一致するか（滑りなし・車輪は浮かない・先端は床から離れている）
#    計画の式は ddz = 0 を仮定しているので、ddz = 0 になる N を与えて比べる
import model as M
p, rng, err = Params(), np.random.default_rng(0), 0
tire_normal = M.tire_normal
for _ in range(200):
    th, dx, dth, V = rng.uniform([0, -1, -10, -6], [2.5, 1, 10, 6])
    X = np.array([0, p.r, th, 0, dx, 0, dth, dx / p.r])
    acc = []
    for N in (0.0, 1.0):
        M.tire_normal = lambda X, p, N=N: N
        acc.append(solve_accel(X, V, p, 0))
    N0 = -acc[0][1] / (acc[1][1] - acc[0][1])            # ddz は N の 1 次式
    a = acc[0] + (acc[1] - acc[0]) * N0
    err = max(err, np.abs(a[[0, 2]] - plan_model([0, th, dx, dth], V, p)[2:]).max())
M.tire_normal = tire_normal
check('計画の式との加速度の差', err, 1e-8)

# 2. 空中（床の力なし・モータなし）で、エネルギーと水平の運動量が保存するか
q = Params(k=0.0, Ir=2e-5)
X, sg = np.array([0, 2.0, np.radians(60), 0, 0.2, 0, 5.0, 8.0]), 1
px = lambda X: (q.m1 + q.m2) * X[4] - q.m2 * q.s * np.sin(X[2] + q.alpha) * X[6]
E0, px0 = energy(X, q), px(X)
for _ in range(5000):
    X, sg = step(X, 0.0, 1e-4, q, sg)
check('空中でのエネルギーの相対誤差（0.5 s）', abs(energy(X, q) / E0 - 1), 1e-8)
check('空中での水平の運動量の相対誤差（0.5 s）', abs(px(X) / px0 - 1), 1e-8)

# 3a. 寝た状態で何もしなければ、動かないか
X, sg = M.rest_state(p), 0
for _ in range(5000):
    X, sg = step(X, 0.0, 1e-4, p, sg)
check('寝た状態で 0.5 s 放置したときの角度の変化', abs(np.degrees(X[2] - M.rest_state(p)[2])), 0.01, '°')

# 3b. 計画の条件（-0.55 m/s、滑りなし）で、計画の式を 5 ms の RK4 で積分した軌道を再現するか
#     計画の式は「床は完全に硬い」と仮定しているので、床を 30 倍硬くして比べる
S.N_SUB = 200
hard = dict(k_tire=9e5, k_tip=9e5, c_tire=767.0, c_tip=329.0)
sim = simulate(Params(mu=1e9, **hard), **V2, runup=False)
S.N_SUB = 50
Y, ref, p, h = np.array([0, p.th0, -0.55, 0]), [], Params(), DT_CTRL
for V in V2['traj']:
    ref.append(np.degrees(Y[1]))
    k1 = plan_model(Y, V, p); k2 = plan_model(Y + h/2*k1, V, p)
    k3 = plan_model(Y + h/2*k2, V, p); k4 = plan_model(Y + h*k3, V, p)
    Y = Y + h/6 * (k1 + 2*k2 + 2*k3 + k4)
check('計画の軌道との角度の差（0.5 s まで）', np.abs(sim['th'][:101] - ref[:101]).max(), 1.0, '°')
print('    時刻 [s]   ', *[f'{t:6.2f}' for t in (0, .05, .1, .15, .2, .25, .3, .4)])
print('    シミュ [°] ', *[f'{sim["th"][int(round(t/h))]:6.1f}' for t in (0, .05, .1, .15, .2, .25, .3, .4)])
print('    計画書 [°]   -27.0  -14.8   13.3   40.8   61.1   74.5   82.6   87.7')

soft = simulate(Params(mu=1e9), **V2, runup=False)
print(f'    参考：ふだんの硬さの床では、差は最大 {np.abs(soft["th"][:101] - ref[:101]).max():.1f}°（0.3 s までは {np.abs(soft["th"][:61] - ref[:61]).max():.1f}°）')

# 4. 積分の刻みを半分にしても、決め直したモデルで滑りありの結果が変わらないか
a = simulate(Params(**S.OCT_DESK), **V2, t_end=0.4)
S.N_SUB = 100
b = simulate(Params(**S.OCT_DESK), **V2, t_end=0.4)
check('刻みを半分にしたときの角度の差（机の条件、0.4 s まで）', np.abs(a['th'][-81:] - b['th'][-81:]).max(), 0.5, '°')

# 5. ギアの遊びとねじれ：空中で減衰・摩擦・モータなしなら、エネルギーが保存するか
q = Params(**{**S.OCT_FLOOR, 'V0': 0.0, 'V0_rev': 0.0, 'Ke': 0.0, 'C_gear': 0.0})
X, sg = np.array([0, 2.0, np.radians(60), 0, 0.2, 0, 5.0, 8.0, np.radians(60), 0.0]), 1
E0 = energy(X, q)
for _ in range(5000):
    X, sg = step(X, 0.0, 1e-4, q, sg)
check('遊びとねじれを入れた、空中でのエネルギーの相対誤差（0.5 s）', abs(energy(X, q) / E0 - 1), 1e-3)

# 6. 遊びをなくし、ギアを 100 倍硬くすると、遊びもねじれもないモデルに一致するか
S.N_SUB = 200
cond = dict(S.OCT_FLOOR, gap=0.0)
a = simulate(Params(**{**cond, 'K_gear': 270.0, 'C_gear': 0.2}), **V2, runup=False, t_end=0.4)
b = simulate(Params(**{**cond, 'K_gear': 0.0}), **V2, runup=False, t_end=0.4)
S.N_SUB = 50
check('硬いギアにしたときの、遊びもねじれもないモデルとの角度の差（0.4 s まで）', np.abs(a['th'] - b['th']).max(), 0.5, '°')

# 7. 左右の差：差を 0 にすると、左右をまとめたモデルに一致するか
now = {**S.DEC, 'dV0': 0.0, 'dV0_rev': 0.0}
a = simulate(Params(**now), t_end=0.4, **TRAJ['v4'])
b = simulate(Params(**{**now, 'lr': False}), t_end=0.4, **TRAJ['v4'])
check('左右の差を 0 にしたときの、左右をまとめたモデルとの角度の差（0.4 s まで）', np.abs(a['th'] - b['th']).max(), 1e-6, '°')

# 8. 左右の差：空中で減衰・摩擦・モータなしなら、左右が違う動きをしてもエネルギーが保存するか
q = Params(**{**S.DEC, 'V0': 0.0, 'V0_rev': 0.0, 'dV0': 0.0, 'dV0_rev': 0.0, 'Ke': 0.0, 'C_gear': 0.0})
X, sg = np.array([0, 2.0, np.radians(60), 0, 0.2, 0, 5.0, 8.0, np.radians(60), 0.0, 0.0, 3.0, 0.0, -2.0]), 1
E0 = energy(X, q)
for _ in range(5000):
    X, sg = step(X, 0.0, 1e-4, q, sg)
check('左右が違う動きをするときの、空中でのエネルギーの相対誤差（0.5 s）', abs(energy(X, q) / E0 - 1), 1e-3)

# 9. 左右の差：左の摩擦が大きければ、前に進むとき左が遅れて左へ曲がり、左右を入れ替えると逆向きに同じだけ曲がるか
a = simulate(Params(**S.DEC), **V2, t_end=0.4)
b = simulate(Params(**{**S.DEC, 'dV0': -S.DEC['dV0'], 'dV0_rev': -S.DEC['dV0_rev']}), **V2, t_end=0.4)
check('左右を入れ替えたときの、向きの和', np.abs(a['yaw'] + b['yaw']).max(), 1e-6, '°')
check('左の摩擦が大きいときに、起き上がり中に曲がる向き（左が負）', a['yaw'][-1] - a['yaw'][a['i0'] + 20], 0.0, '°')

print('\nすべて合格' if ok_all else '\n不合格の項目あり')
raise SystemExit(0 if ok_all else 1)
