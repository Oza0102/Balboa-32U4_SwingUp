"""簡略モデルの値を、12 月の実機の記録（v2 を 6 回、v3 を 3 回）に合わせる。 → simple_params.json

値は充電した後のもの。どれが正しいかは記録だけでは決まらないので、同じくらい合う組を複数保存する。
v4 の 3 回は当てはめに使わず、確認に使う。
"""
import json
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from scipy.optimize import least_squares, minimize
from simple_model import HERE, S, play, with_power

POWER = {'充電前': S.LOW, '充電後': 1.0}
FIT = [('v2', '充電前'), ('v2', '充電後'), ('v3', '充電前')]      # 当てはめに使う記録
CHECK = [('v4', '充電後')]
T = np.arange(0, 0.501, 0.01)
WEIGHT = np.where(T <= 0.3, 1.0, 0.3)
REAL = {}
for key in FIT + CHECK:
    logs = [S.load_log(f) for f in S.DEC_LOGS[key]]
    REAL[key] = np.mean([l['th'][:len(T)] for l in logs], axis=0), np.mean([l['runup_ms'] for l in logs])


def params(z):
    return dict(k=abs(z[0]) * 0.01, V0=z[1], V0_rev=z[2], Ir=abs(z[3]) * 1e-4, alpha=np.radians(11.4))


def angles(p, key):
    X, ms = play(with_power(p, POWER[key[1]]), **S.TRAJ[key[0]])
    return (np.full(len(T), -27.0) if X is None else np.degrees(X[::2, 1])), ms


def residual(p):
    out = []
    for key in FIT:
        th, ms = angles(p, key)
        out += [*(WEIGHT * (th - REAL[key][0]) / 20), (ms - REAL[key][1]) / 20]
    return np.array(out)


def fit(z0):
    """助走の時間が 5 ms 刻みで跳ぶため局所解が多い。微分を使う当てはめの後、微分を使わない方法で仕上げる"""
    q = least_squares(lambda z: residual(params(z)), z0, diff_step=0.01, x_scale=[1, 0.3, 0.3, 3], max_nfev=60)
    return minimize(lambda z: 0.5 * np.sum(residual(params(z))**2), q.x, method='Nelder-Mead', options=dict(maxfev=250, xatol=1e-3, fatol=1e-4))


if __name__ == '__main__':
    with ProcessPoolExecutor() as ex:
        res = sorted(ex.map(fit, [(k, V0, 1.2, Ir) for k in (1.5, 2.0, 2.5, 3.0, 3.5) for V0, Ir in ((0.5, 2.0), (0.7, 4.0), (0.9, 6.0))]), key=lambda q: q.fun)
    print('初期値ごとの残差:', ' '.join(f'{q.fun:.2f}(k={params(q.x)["k"]:.4f})' for q in res))
    chosen = []                                   # 残差が最良の 1.3 倍以内で、k が 6% 以上離れた組を全部残す（どれが正しいかは、この記録では決まらない）
    for q in res:
        p = params(q.x)
        if q.fun <= 1.3 * res[0].fun and all(abs(p['k'] / c['k'] - 1) > 0.06 for c in chosen):
            chosen.append(p)
    chosen.sort(key=lambda p: p['k'])
    (HERE / 'simple_params.json').write_text(json.dumps([{k: float(f'{v:.6g}') for k, v in p.items()} for p in chosen], indent=1) + '\n')
    for p in chosen:
        print('\n値:', {k: float(f'{v:.4g}') for k, v in p.items()})
        for key in FIT + CHECK:
            th, ms = angles(p, key)
            e = th - REAL[key][0]
            print(f"  {key[0]}・{key[1]}{'（確認用）' if key in CHECK else ''}：角度の差 {np.sqrt(np.mean(e[:31]**2)):.1f} deg（0.3 s まで）・{np.sqrt(np.mean(e**2)):.1f} deg（0.5 s まで）、"
                  f'最大 計算 {th.max():.0f} / 実機 {REAL[key][0].max():.0f} deg、助走 計算 {ms} / 実機 {REAL[key][1]:.0f} ms')
