"""実機の記録（SwingupRunup_v5_000〇.txt）を、計算の予想と v4 の記録に重ねて表示する。 → compare_log.png

予想に使ったモデルの値は、どれも v5 の記録を見る前に決めたもの。
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'trajectory'))
from simple_model import S, play
from model import Params
from plot_style import BLUE, INK, ORANGE, SUB, plt

EQ = 90 - np.degrees(S.DEC['alpha'])              # つり合う角度 [deg]
T = np.arange(0, 0.501, 0.01)
SIMPLE = json.loads((HERE.parent / 'trajectory/simple_params.json').read_text())
N_VARY = 24


def detailed(job):
    """詳しいモデルでの（時刻 T の角度、助走の時間 [ms]）。seed = None なら代表の値、数字なら回ごとのばらつきを入れた値"""
    name, seed = job
    cond = S.DEC if seed is None else S.vary(S.DEC, np.random.default_rng(seed))
    s = S.simulate(Params(**cond), **S.TRAJ[name])
    return np.interp(T, s['t'], s['th']), s['runup_s'] * 1e3


def describe(label, t, th, ms):
    k = int(np.argmax(th > EQ))
    cross = ('つり合う角度に届かない' if th[k] <= EQ else
             f'つり合う角度に {np.interp(EQ, th[k - 1:k + 1], t[k - 1:k + 1]):.2f} s、{(th[k + 1] - th[k - 1]) / (t[k + 1] - t[k - 1]):.0f} deg/s で到達')
    print(f'  {label}：助走 {ms:.0f} ms、' + '、'.join(f'{x} s {np.interp(x, t, th):.0f}' for x in (0.1, 0.2, 0.3, 0.4, 0.5))
          + f' deg、最大（0.5 s まで）{th[t <= 0.501].max():.0f} deg、{cross}')


def main():
    names = ('v4', 'v5')
    logs = {n: [S.load_log(f) for f in S.DEC_LOGS[n, '充電後']] for n in names}
    jobs = [(n, s) for n in names for s in [None, *range(N_VARY)]]
    with ProcessPoolExecutor() as ex:
        res = dict(zip(jobs, ex.map(detailed, jobs)))
    fig, ax = plt.subplots(1, 3, figsize=(16, 5))
    for a, n in zip(ax, names):
        simple = [(np.degrees(X[::2, 1]), ms) for X, ms in (play(p, **S.TRAJ[n]) for p in SIMPLE)]
        print(n)
        for i, l in enumerate(logs[n], 1):
            describe(f"実機 {i} 回目（{l['batt']:.2f} V）", l['t'], l['th'], l['runup_ms'])
        describe('詳しいモデル', T, *res[n, None])
        for p, r in zip(SIMPLE, simple):
            describe(f"簡略モデル（Kt/Ra = {p['k']:.4f}）", T, *r)
        mean = np.mean([th for th, _ in simple], axis=0)
        rms = lambda calc: ' / '.join(f"{np.sqrt(np.mean((l['th'][:31] - calc[:31])**2)):.1f}" for l in logs[n])
        print(f'  角度の差の二乗平均（0.3 s まで、実機 1～3 回目）：詳しいモデル {rms(res[n, None][0])}、簡略モデル {rms(mean)} deg')
        a.fill_between(T, *np.percentile([res[n, s][0] for s in range(N_VARY)], [10, 90], axis=0), color=BLUE, alpha=0.18, lw=0,
                       label='詳しいモデル（回ごとのばらつき）')
        a.plot(T, res[n, None][0], color=BLUE, lw=2, label='詳しいモデル（代表の値）')
        for i, (th, _) in enumerate(simple):
            a.plot(T, th, color=ORANGE, lw=1.2, ls='--', label='簡略モデル（値の組 5 つ）' if i == 0 else None)
        for i, l in enumerate(logs[n]):
            a.plot(l['t'], l['th'], color=INK, lw=1.8, label='実機（3 回）' if i == 0 else None)
        a.set_title(f'{n}：実機と計算の角度 θ [deg]')
    for n, color in (('v4', ORANGE), ('v5', BLUE)):
        for i, l in enumerate(logs[n]):
            ax[2].plot(l['t'], l['th'], color=color, lw=1.8, label=f'{n}（実機 3 回）' if i == 0 else None)
    ax[2].set_title('実機どうしの比較 θ [deg]')
    for a in ax:
        a.axhline(EQ, color=SUB, lw=1, ls=':')
        a.text(0.495, EQ - 2, 'つり合う角度', color=SUB, fontsize=9, ha='right', va='top')
        a.set(xlim=(0, 0.5), ylim=(-32, 130), xlabel='起き上がりに切り替えてからの時刻 [s]')
        a.legend(loc='upper left')
    fig.tight_layout()
    fig.savefig(HERE / 'compare_log.png', dpi=130)
    print('保存: compare_log.png')


if __name__ == '__main__':
    main()
