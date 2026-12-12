"""12 月の実機の記録（軌道 v2〜v5、15 回）と詳しいモデルを比べる。 → compare_december.png

帯は、回ごとのばらつき（摩擦、遊び、重心の向き、左右の差）を入れて 24 回計算したときの、上下 10% を除いた範囲。
助走で目標の速さに届かず、起き上がりを始めなかった計算は除く。
"""
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from model import Params
from plot_style import BLUE, LOG, SUB, plt
from simulate import DEC, DEC_LOGS, DEC_LOW, HERE, TRAJ, load_log, simulate, vary

COND = {'充電後': DEC, '充電前': DEC_LOW}
T = np.arange(0, 0.501, 0.01)
N_VARY = 24


def run(job):
    """（角度、左右のカウントの差、助走の時間 [ms]）。seed = None なら代表の値"""
    (name, batt), seed = job
    cond = COND[batt] if seed is None else vary(COND[batt], np.random.default_rng(seed))
    try:
        s = simulate(Params(**cond), **TRAJ[name])
    except RuntimeError:
        return None
    d = s['cL'] - s['cR']
    return np.interp(T, s['t'], s['th']), np.interp(T, s['t'], d - d[s['i0']]), s['runup_s'] * 1e3


def main():
    jobs = [(key, seed) for key in DEC_LOGS for seed in [None, *range(N_VARY)]]
    with ProcessPoolExecutor() as ex:
        res = dict(zip(jobs, ex.map(run, jobs)))
    fig, axes = plt.subplots(2, 5, figsize=(17, 7), sharex=True, sharey='row')
    for col, (key, files) in enumerate(DEC_LOGS.items()):
        logs = [load_log(f) for f in files]
        sim, many = res[key, None], [r for s in range(N_VARY) if (r := res[key, s])]
        real = [[np.interp(T, l['t'], l['th']) for l in logs],
                [np.interp(T, l['t'], l['cL'] - l['cR']) - (l['cL'] - l['cR'])[0] for l in logs]]
        for row in (0, 1):
            ax = axes[row, col]
            ax.fill_between(T, *np.percentile([m[row] for m in many], [10, 90], axis=0), color=BLUE, alpha=0.18, lw=0, label='計算（回ごとのばらつき）')
            for n, y in enumerate(real[row]):
                ax.plot(T, y, color=LOG, lw=1.8, label='実機（3 回）' if n == 0 else None)
            ax.plot(T, sim[row], color=BLUE, lw=2, label='計算（代表の値）')
        axes[0, col].axhline(90 - np.degrees(DEC['alpha']), color=SUB, lw=1, ls=':')
        axes[0, col].set_title(f'{key[0]}・{key[1]}（{np.mean([l["batt"] for l in logs]):.2f} V）')
        axes[1, col].set_xlabel('切り替えてからの時刻 [s]')
        print(f"{key[0]}・{key[1]}：最大（0.5 s まで）実機 {' / '.join(f'{y.max():.0f}' for y in real[0])} deg、計算 {sim[0].max():.0f} deg、"
              f"助走 実機 {' / '.join(f'{l['runup_ms']:.0f}' for l in logs)} ms、計算 {sim[2]:.0f} ms、"
              f"角度の差（0.3 s まで、3 回の平均と）{np.sqrt(np.mean((sim[0][:31] - np.mean(real[0], axis=0)[:31])**2)):.1f} deg")
    axes[0, 0].set_ylabel('基板の角度 θ [deg]')
    axes[1, 0].set_ylabel('左右のカウントの差（左 − 右）')
    axes[0, 0].set(xlim=(0, 0.5), ylim=(-35, 130))
    axes[0, 0].legend(loc='upper left')
    fig.tight_layout()
    fig.savefig(HERE / 'compare_december.png', dpi=120)
    print('保存: compare_december.png')


if __name__ == '__main__':
    main()
