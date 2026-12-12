"""値を合わせた簡略モデルで、起き上がりの電圧の軌道を作る（直接法：多重シューティング、CasADi＋IPOPT）。 → swingup_v5.csv

助走（電圧、上げ方、切り替える速さ）は v4 と同じものを使い、起き上がりの電圧 200 点だけを決める。
値の違う 12 通りの条件に同じ電圧をかけ、そのすべてで、つり合う角度の近くまで起き上がるようにする。
"""
import argparse
import json
import sys
import time
import casadi as ca
import numpy as np
from simple_model import DT, HERE, S, play, rates, runup, step, with_power

N = 200                                           # 電圧の点数（5 ms ごと、1 s）
V_MAX = 7.0
N_COND = 12
ap = argparse.ArgumentParser()
ap.add_argument('--window', type=float, nargs=2, default=(0.3, 0.45), help='角度を評価する時間 [s]')
ap.add_argument('--mu', type=float, default=0.50, help='起き上がりで使ってよい摩擦係数')
ap.add_argument('--out', default='swingup_v5.csv', help='保存するファイル')
args = ap.parse_args()
K1, K2, MU = round(args.window[0] / DT), round(args.window[1] / DT), args.mu
RUN = {n: S.TRAJ['v4'][n] for n in ('v_runup', 'ramp', 'trigger_counts')}
PARAMS = json.loads((HERE / 'simple_params.json').read_text())     # 記録に合う値の組（充電後）


def conditions(n, lo=0.8, hi=1.05, seed=0):
    """ばらつかせた条件。値の組を順に使い、モータの力は、充電後の lo〜hi 倍（充電前は約 0.91 倍）にする"""
    rng, out = np.random.default_rng(seed), []
    for i in range(n):
        p = with_power(PARAMS[i % len(PARAMS)], lo + (hi - lo) * (i + 0.5) / n)
        out.append(dict(p, V0=p['V0'] + rng.uniform(-0.1, 0.1), V0_rev=p['V0_rev'] + rng.uniform(-0.12, 0.12),
                        alpha=p['alpha'] + np.radians(rng.uniform(-1, 1))))
    return out


def solve(conds, guess, cap=16.0, max_iter=1500):
    """(電圧、評価値、IPOPT の結果、反復回数)。cap：角度の外れ（10° を 1 とした 2 乗）を頭打ちにする大きさ"""
    opti = ca.Opti()
    U = opti.variable(1, N)
    opti.subject_to(opti.bounded(-V_MAX, U, V_MAX))
    opti.subject_to(U[N - 1] == 0)
    opti.set_initial(U, guess)
    J = 0.002 * ca.sumsqr(U) * DT + 5e-5 * ca.sumsqr(U[1:] - U[:-1]) / DT
    x, v = ca.SX.sym('x', 4), ca.SX.sym('v')
    for p in conds:
        X0, _ = runup(p, **RUN)
        if X0 is None:
            raise RuntimeError('助走が目標の速さに届かない条件がある')
        X0 = X0 * [0, 1, 1, 1]
        _, F, Nn = rates(x, v, p, ca)
        f = ca.Function('f', [x, v], [step(x, v, p, ca, lambda a: ca.vertcat(*a)), F, Nn]).map(K2)
        X, s = opti.variable(4, K2 + 1), opti.variable(1, K2)
        Xn, F, Nn = f(X[:, :-1], U[:K2])
        opti.subject_to(X[:, 0] == X0)
        opti.subject_to(X[:, 1:] == Xn)           # 運動方程式
        opti.subject_to(opti.bounded(0, s, 5))
        opti.subject_to(F - MU * Nn - s <= 0)     # 滑らない
        opti.subject_to(-F - MU * Nn - s <= 0)
        opti.subject_to(opti.bounded(np.radians(-40), X[1, :], np.radians(200)))
        e2 = ((X[1, K1:] - (np.pi / 2 - p['alpha'])) / np.radians(10))**2
        cost = ca.sum2(e2 / (1 + e2 / cap) + 0.15 * (X[2, K1:] / 0.3)**2) / (K2 - K1 + 1) + 2.0 * ca.sum2(s) / 10
        J += cost / len(conds)
        Y = [X0]                                  # 状態の初期値：推定した電圧での再生
        for k in range(K2):
            Y.append(np.clip(step(Y[-1], guess[k], p), [-2, -0.6, -3, -20], [2, 3.0, 3, 20]))
        opti.set_initial(X, np.array(Y).T)
    opti.minimize(J)
    opti.solver('ipopt', {'print_time': False, 'expand': True}, {'print_level': 0, 'sb': 'yes', 'max_iter': max_iter, 'mu_strategy': 'adaptive'})
    try:
        opti.solve()
    except RuntimeError:
        pass                                      # 収束しなかったときも、最後の値を返して stats で知らせる
    st = opti.stats()
    return np.array(opti.debug.value(U)).ravel(), float(opti.debug.value(J)), st['return_status'], st['iter_count']


def report(u, conds):
    peaks = [np.degrees(play(p, u, 0.7, **RUN)[0][:, 1]) for p in conds]
    print('   再生した最大角（条件ごと）:', ' '.join(f'{q.max():.0f}' for q in peaks), '°')


def main():
    t = np.arange(N) * DT
    shapes = {'短め': np.interp(t, [0, .03, .12, .35, .6, 1], [-2, -2, 6, 6, 1, 0]),
              '長め': np.interp(t, [0, .05, .15, .45, .7, 1], [-2, -1, 6.5, 6.5, 1, 0]),
              '弱め': np.interp(t, [0, .05, .15, .30, .5, 1], [-1, 0, 5, 5, 1, 0])}
    conds, best = conditions(N_COND), None
    for name, g in shapes.items():
        t0 = time.time()
        u, J, st, it = solve([with_power(PARAMS[len(PARAMS) // 2], 0.9)], g)                # 1. 代表の 1 条件
        print(f'[{name}] 1 条件: {st}、{it} 回、評価 {J:.3f}、{time.time() - t0:.0f} s', flush=True)
        t0 = time.time()
        u, J, st, it = solve(conds, u)                                # 2. その答えから、全部の条件
        print(f'[{name}] {N_COND} 条件: {st}、{it} 回、評価 {J:.3f}、{time.time() - t0:.0f} s', flush=True)
        report(u, conds)
        if st in ('Solve_Succeeded', 'Solved_To_Acceptable_Level') and (best is None or J < best[1]):
            best = u, J, name
    if best is None:
        sys.exit('どの初期値からも収束しなかった')
    u = best[0]
    np.savetxt(HERE / args.out, np.column_stack([t, u]), delimiter=',', header='t,V', comments='', fmt=('%.3f', '%.6f'))
    print(f'採用: {best[2]}（評価 {best[1]:.3f}）→ {args.out}\nV（50 ms ごと）:', np.round(u[::10], 1))


if __name__ == '__main__':
    main()
