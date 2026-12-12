"""起き上がりのアニメーション（詳しいモデル）を GIF に保存する。

python animate.py v5                 12 月のロボットに、軌道 v5 を流す → animate_v5.gif
python animate.py v5 --power 0.8     モータの力を 0.8 倍にする（電池が減ったとき）
"""
import argparse
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Circle, Polygon
from model import Params
from plot_style import BLUE, INK, LOG, ORANGE, SUB, plt
from simulate import DEC, DEC_LOGS, HERE, TRAJ, load_log, simulate, with_power

ap = argparse.ArgumentParser()
ap.add_argument('traj', choices=list(TRAJ))
ap.add_argument('--power', type=float, default=1.0, help='モータの力の倍率（充電後を 1 とする）')
ap.add_argument('--slow', type=float, default=8, help='何倍ゆっくり再生するか')
args = ap.parse_args()
p = Params(**with_power(DEC, args.power))
s = simulate(p, **TRAJ[args.traj])
logs = [load_log(f) for f in DEC_LOGS.get((args.traj, '充電後'), [])] if args.power == 1 else []

fig, (ax, ag) = plt.subplots(2, 1, figsize=(6.4, 6), height_ratios=[1.2, 1], layout='constrained')
ax.set(aspect='equal', xlim=(s['x'].min() - 0.07, s['x'].max() + 0.11), ylim=(-0.012, 0.15), xlabel='x [m]',
       title=f'軌道 {args.traj}（{args.slow:g} 倍スロー）')
ax.axhline(0, color=INK, lw=1.5)
wheel = ax.add_patch(Circle((0, 0), p.r, fc='#dddddd', ec=INK, lw=2))
spokes = [ax.plot([], [], color=SUB, lw=1.5)[0] for _ in range(2)]
board = ax.add_patch(Polygon([[0, 0]], color=BLUE, lw=0, zorder=3))
axle = ax.add_patch(Circle((0, 0), 0.002, color='white', zorder=4))
com, = ax.plot([], [], 'o', color=INK, ms=8, mec='white', mew=1.5, zorder=5)       # 重心
slip_mark, = ax.plot([], [], color=ORANGE, lw=5, solid_capstyle='butt')
text = ax.text(0.01, 0.97, '', transform=ax.transAxes, va='top')
for i, l in enumerate(logs):
    ag.plot(l['t'], l['th'], color=LOG, lw=1.5, label='実機（3 回）' if i == 0 else None)
ag.plot(s['t'], s['th'], color=BLUE, lw=2, label='計算')
ag.axhline(90 - np.degrees(p.alpha), color=SUB, lw=1, ls=':')
ag.axvline(0, color=SUB, lw=1, ls=':')
cursor, = ag.plot([], [], 'o', color=BLUE, ms=8, mec='white', mew=1.5)
ag.set(xlim=(s['t'][0], s['t'][-1]), ylim=(-40, 120), xlabel='時刻 [s]', title='基板の角度 θ [deg]')
ag.legend(loc='upper left')


def draw(i):
    x, z, th, psi = s['x'][i], s['z'][i], np.radians(s['th'][i]), s['psi'][i]
    wheel.center = axle.center = x, z
    for j, line in enumerate(spokes):
        c, d = p.r * np.cos(-psi + j * np.pi / 2), p.r * np.sin(-psi + j * np.pi / 2)
        line.set_data([x - c, x + c], [z - d, z + d])
    a = np.linspace(-np.pi / 2, np.pi / 2, 20)
    bx = np.r_[p.L_tip + p.r_tip * np.cos(a), -p.r_tip * np.cos(a)]
    bz = np.r_[p.r_tip * np.sin(a), -p.r_tip * np.sin(a)]
    board.set_xy(np.c_[x + bx * np.cos(th) - bz * np.sin(th), z + bx * np.sin(th) + bz * np.cos(th)])
    com.set_data([x + p.s * np.cos(th + p.alpha)], [z + p.s * np.sin(th + p.alpha)])
    slipping = abs(s['slip'][i]) > 0.01
    slip_mark.set_data([x - 0.02, x + 0.02] if slipping else [], [-0.003, -0.003] if slipping else [])
    text.set_text(f"{'助走' if s['t'][i] < -1e-9 else '起き上がり'}  t = {s['t'][i]:+.2f} s   θ = {s['th'][i]:.0f} deg   V = {s['V'][i]:+.1f} V"
                  + ('\nタイヤが滑っている' if slipping else ''))
    cursor.set_data([s['t'][i]], [s['th'][i]])


SKIP = 2                                          # 2 周期（10 ms）ごとに 1 コマ
out = f'animate_{args.traj}.gif' if args.power == 1 else f'animate_{args.traj}_power{args.power:g}.gif'
FuncAnimation(fig, draw, frames=range(0, len(s['t']), SKIP)).save(HERE / out, PillowWriter(fps=round(1 / (0.005 * SKIP * args.slow))), dpi=70)
print('保存:', out)
