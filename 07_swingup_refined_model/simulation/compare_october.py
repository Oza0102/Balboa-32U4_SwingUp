"""06 の実機の記録（10 月。床と机で 3 回ずつ）と、計画したときのモデル・詳しいモデルを比べる。 → compare_october.png"""
from model import Params
from plot_style import BLUE, LOG, ORANGE, plt
from simulate import DESK, DESK_MU, FLOOR, HERE, OCT_DESK, OCT_FLOOR, PLAN, TRAJ, load_log, peak, rms_error, simulate

T_END = 0.6
# （場所、記録、[(凡例、値の組のリスト、色、線種)]）。値の組が 3 つあるものは、実機の 1〜3 回目にそれぞれ対応する
CASES = [('床', FLOOR, [('計画したときのモデル', [PLAN], ORANGE, '--'), ('詳しいモデル', [OCT_FLOOR], BLUE, '-')]),
         ('机', DESK, [('詳しいモデル（床と同じ μ = 1.0）', [OCT_FLOOR], ORANGE, '--'),
                      ('詳しいモデル（μ = 0.64、0.68、0.70）', [dict(OCT_DESK, mu=m) for m in DESK_MU], BLUE, '-')])]

fig, axes = plt.subplots(2, 2, figsize=(11, 7.5), sharex=True, sharey='row')
for col, (place, files, sims) in enumerate(CASES):
    logs = [load_log(f) for f in files]
    print(f'{place}  実機：最大 ' + ' / '.join(f'{peak(l):.1f}' for l in logs) + ' deg、助走 ' + ' / '.join(f"{l['runup_ms']:.0f}" for l in logs) + ' ms')
    for row, key in enumerate(('th', 'w_angle')):
        for i, l in enumerate(logs):
            m = l['t'] <= T_END
            axes[row, col].plot(l['t'][m], l[key][m], color=LOG, lw=1.5, label='実機（3 回）' if i == 0 else None)
    for label, conds, color, ls in sims:
        for n, cond in enumerate(conds):
            s = simulate(Params(**cond), **TRAJ['v2'], t_end=T_END)
            m = s['t'] >= -1e-9
            for row, key in enumerate(('th', 'w_angle')):
                axes[row, col].plot(s['t'][m], s[key][m], color=color, ls=ls, lw=2, label=label if n == 0 else None)
            target = logs if len(conds) == 1 else [logs[n]]
            print(f"  {label}{'' if len(conds) == 1 else f' {n + 1} 回目'}：最大 {peak(s):.1f} deg、助走 {s['runup_s'] * 1e3:.0f} ms、"
                  '角度の差（0.3 s まで）' + ' / '.join(f'{rms_error(s, l):.1f}' for l in target) + ' deg')
    axes[0, col].set_title(f'{place}：基板の角度 θ [deg]')
    axes[1, col].set_title(f'{place}：車輪の回転角（車体基準）[rad]')
    axes[1, col].set_xlabel('起き上がりに切り替えてからの時刻 [s]')
    axes[0, col].legend(loc='upper left')
axes[0, 0].set(xlim=(0, T_END), ylim=(-40, 150))
fig.tight_layout()
fig.savefig(HERE / 'compare_october.png', dpi=140)
print('保存: compare_october.png')
