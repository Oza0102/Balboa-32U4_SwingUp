"""モデルの「値」と「構造」のどちらが精度に効いているかを、12 月の実機の記録 15 回で調べる。

数値は、実機 3 回の平均との角度の差の二乗平均 [deg]（0.3 s まで）。
どのモデルも、v2 と v3 の記録に値を合わせている（詳しいモデルのモータの力の倍率だけは、v4 の記録に合わせた）。
v5 の記録は、どのモデルの当てはめにも使っていない。
"""
import json
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from scipy.optimize import least_squares, minimize
from fit_simple import POWER, T, residual
from simple_model import HERE, S, play, with_power
from model import Params

PLAN = dict(k=0.0217, V0=0.73, V0_rev=0.73, Ir=0.0, alpha=np.radians(10))     # 06 で軌道を計画したときの値
REAL = {key: np.mean([S.load_log(f)['th'][:31] for f in files], axis=0) for key, files in S.DEC_LOGS.items()}
rms = lambda th, key: np.sqrt(np.mean((th - REAL[key])**2))


def no_rotor(z):
    return dict(k=abs(z[0]) * 0.01, V0=z[1], V0_rev=z[2], Ir=0.0, alpha=np.radians(11.4))


def fit(z0):
    q = least_squares(lambda z: residual(no_rotor(z)), z0, diff_step=0.01, x_scale=[1, 0.3, 0.3], max_nfev=60)
    return minimize(lambda z: 0.5 * np.sum(residual(no_rotor(z))**2), q.x, method='Nelder-Mead', options=dict(maxfev=200, xatol=1e-3, fatol=1e-4))


def simple_error(p, key):
    X, _ = play(with_power(p, 1.0 if p is PLAN else POWER[key[1]]), t_end=0.3, **S.TRAJ[key[0]])
    return rms(np.degrees(X[::2, 1]), key)


def detailed_error(key):
    s = S.simulate(Params(**(S.DEC if key[1] == '充電後' else S.DEC_LOW)), **S.TRAJ[key[0]], t_end=0.4)
    return rms(np.interp(T[:31], s['t'], s['th']), key)


def main():
    with ProcessPoolExecutor() as ex:
        best = min(ex.map(fit, [(k, V0, 1.2) for k in (1.0, 1.4, 1.8, 2.2, 2.8) for V0 in (0.4, 0.7)]), key=lambda q: q.fun)
    values = no_rotor(best.x)
    print('回転子の慣性なしで合わせた値:', {k: round(float(v), 4) for k, v in values.items()})
    models = {'簡略・計画したときの値': [PLAN], '簡略・値だけ合わせ直す': [values],
              '簡略・値を合わせ直し、回転子の慣性を入れる': json.loads((HERE / 'simple_params.json').read_text())}
    print('記録:', ' | '.join('・'.join(key) for key in REAL))
    for label, ps in models.items():
        e = [[simple_error(p, key) for p in ps] for key in REAL]
        print(f'{label}:', ' | '.join(f'{q[0]:.1f}' if len(q) == 1 else f'{min(q):.1f}～{max(q):.1f}' for q in e))
    print('詳しいモデル:', ' | '.join(f'{detailed_error(key):.1f}' for key in REAL))


if __name__ == '__main__':
    main()
