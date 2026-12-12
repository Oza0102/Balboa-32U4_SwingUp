"""swingup_v2.png（軌道と感度の図）を作る。

最適化は解き直さず、保存済みの最適化結果 SwingupRunup/trajectory2.h の電圧 V(t) を
swingup_v2.py のモデルに流して（RK4、5 ms）、状態を計算し直す。IPOPT は不要。

使い方: python plot_swingup_v2.py [出力先.png]
"""
import re, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from swingup_v2 import P, dyn, ground

FOLDER = Path(__file__).resolve().parent
TRAJ = FOLDER / 'SwingupRunup' / 'trajectory2.h'
OUT = FOLDER / 'swingup_v2.png'
DT, V0_RUN = 0.005, -0.55

BLUE, ORANGE, AQUA = '#257de0', '#f47230', '#00b894'
INK, SUB, GRID = '#191919', '#666666', '#e6e6e6'


def load_voltage():
    src = TRAJ.read_text(encoding='utf-8')
    U = np.array([float(v) for v in re.findall(r'-?\d+\.\d+', src[src.rindex('{'):])])
    assert len(U) == 200, f'点数が違う: {len(U)}'
    return U


def simulate(U, v0=V0_RUN, **change):
    p = {**P, **change}
    f = lambda x, u: np.array(dyn(x, u, p)).ravel()
    X = [np.array([0, P['th0'], v0, 0.0])]
    for u in U:
        x = X[-1]
        k1 = f(x, u); k2 = f(x + DT/2*k1, u); k3 = f(x + DT/2*k2, u); k4 = f(x + DT*k3, u)
        X.append(x + DT/6*(k1 + 2*k2 + 2*k3 + k4))
    return np.array(X).T


def needed_mu(X, U):
    out = []
    for i, u in enumerate(U):
        F, N = ground(X[:, i], np.array(dyn(X[:, i], u)).ravel())
        out.append(abs(float(F)) / float(N))
    return np.array(out)


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else OUT
    U = load_voltage()
    t = np.arange(len(U) + 1) * DT
    X = simulate(U)
    th, mu = np.degrees(X[1]), needed_mu(X, U)

    plt.rcParams.update({
        'font.family': 'Meiryo', 'font.size': 10, 'text.color': INK, 'axes.labelcolor': SUB,
        'axes.edgecolor': '#bbbbbb', 'xtick.color': SUB, 'ytick.color': SUB,
        'axes.spines.top': False, 'axes.spines.right': False,
        'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True,
        'axes.titlesize': 11, 'axes.titlelocation': 'left', 'lines.linewidth': 2})
    fig = plt.figure(figsize=(11.5, 7.2), layout='constrained')
    gs = fig.add_gridspec(3, 2, width_ratios=[1, 1.12])
    a1 = fig.add_subplot(gs[0, 0]); a2 = fig.add_subplot(gs[1, 0], sharex=a1)
    a3 = fig.add_subplot(gs[2, 0], sharex=a1); b = fig.add_subplot(gs[:, 1])

    limit = dict(color=SUB, lw=1, ls=(0, (4, 3)))
    peak = dict(marker='o', ms=7, mfc=BLUE, mec='white', mew=1.5, ls='none')

    i = th.argmax()
    a1.plot(t, th, color=BLUE); a1.plot(t[i], th[i], **peak)
    a1.axhline(80, **limit)
    a1.annotate(f'最大 {th[i]:.1f}°', (t[i], th[i]), (0, 8), textcoords='offset points', ha='center')
    a1.text(1.0, 74, '直立の目標 80°', ha='right', va='top', color=SUB)
    a1.set(title='計画した基板の角度 θ [°]', ylim=(-40, 115), yticks=[-30, 0, 30, 60, 90])

    i = U.argmax()
    a2.stairs(U, t, color=BLUE, baseline=None, lw=2); a2.plot(t[i] + DT/2, U[i], **peak)
    for s in (1, -1):
        a2.axhline(s*P['Vmax'], **limit)
    a2.annotate(f'最大 {U[i]:.2f} V', (t[i], P['Vmax']), (0, 5), textcoords='offset points', ha='center')
    a2.text(1.0, P['Vmax'] - 0.5, '上限 ±6.5 V', ha='right', va='top', color=SUB)
    a2.set(title='モータ電圧 V（1 輪あたり）[V]', ylim=(-8, 9.5), yticks=[-6, -3, 0, 3, 6])

    a3.plot(t[:-1], mu, color=BLUE)
    a3.axhline(P['mu'], **limit)
    a3.text(1.0, P['mu'] - 0.03, '制約 μ = 0.7', ha='right', va='top', color=SUB)
    a3.annotate('反転直後は制約いっぱい', (0.035, 0.64), (14, -3), textcoords='offset points', va='center')
    a3.set(title='滑らないために必要な摩擦係数 |F| / N', ylim=(0, 0.8), xlim=(0, 1.0), xlabel='時刻 [s]')
    for a in (a1, a2):
        a.tick_params(labelbottom=False)

    cases = [('助走 −0.60 m/s', dict(v0=-0.60), ORANGE, '-'),
             ('k = 0.029', dict(k=0.029), AQUA, '-'),
             ('計画どおり', {}, BLUE, '-'),
             ('k = 0.018', dict(k=0.018), AQUA, '--'),
             ('助走 −0.50 m/s', dict(v0=-0.50), ORANGE, '--'),
             ('α の符号が逆', dict(alpha=-P['alpha']), SUB, '-.')]
    n = round(0.3/DT) + 1
    print('最大角 %.2f°  最大電圧 %.2f V  必要な μ の最大 %.3f' % (th.max(), U.max(), mu.max()))
    print('必要な μ（0〜50 ms）', mu[:11].round(3))
    for name, change, color, ls in cases:
        y = np.degrees(simulate(U, **change)[1])[:n]
        plan = not change
        b.plot(t[:n], y, color=color, ls=ls, lw=3 if plan else 2, zorder=3 if plan else 2)
        b.annotate(f'{name}　{y[-1]:.0f}°', (t[n-1], y[-1]), (8, 0), textcoords='offset points',
                   va='center', annotation_clip=False, fontweight='bold' if plan else 'normal')
        print(f'{name}: θ(0.3 s) = {y[-1]:.1f}°  最小 {y.min():.1f}°')
    b.set(title='条件がずれたときの角度 θ [°]（同じ電圧を流した計算）', xlim=(0, 0.3), ylim=(-40, 115),
          yticks=[-30, 0, 30, 60, 90], xlabel='時刻 [s]')

    fig.suptitle('起き上がり軌道（助走 −0.55 m/s から）と、条件のずれに対する感度',
                 x=0.01, ha='left', fontsize=13, fontweight='bold')
    if out.exists() and len(sys.argv) < 2:
        print('上書き:', out)
    fig.savefig(out, dpi=180, facecolor='white', bbox_inches='tight', pad_inches=0.15)
    print('保存:', out)


if __name__ == '__main__':
    main()
