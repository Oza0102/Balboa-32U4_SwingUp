"""swingup_v5.csv から、実機のプログラムが読む SwingupRunup_v5/trajectory5.h と、グラフ swingup_v5.png を作る。"""
import json
import numpy as np
from simple_model import DT, HERE, S, play, with_power
from model import Params
from plot_style import BLUE, ORANGE, SUB, plt

V4 = S.TRAJ['v4']
EQ = 90 - np.degrees(S.DEC['alpha'])              # つり合う角度 [deg]


def write_header(V):
    body = ',\n  '.join(', '.join(f'{v:.3f}' for v in V[i:i + 8]) for i in range(0, len(V), 8))
    speed = V4['trigger_counts'] / S.CPR * np.pi / 0.02 * 0.04
    (HERE.parent / 'SwingupRunup_v5/trajectory5.h').write_text(f'''// 自動生成：trajectory/make_trajectory_h.py（手で編集しない）
// 1 区間 5 ms ごとの、1 輪あたりのモータ電圧 [V]
#pragma once
#include <avr/pgmspace.h>
const uint16_t TRAJ_N = {len(V)};
const uint32_t TRAJ_DT_US = 5000;
const float TRAJ_V_RUNUP = {V4['v_runup']:.3f};   // 助走の電圧 [V]（後ろ向き。v4 と同じ）
const float TRAJ_RAMP_S = {V4['ramp']:.3f};     // 助走の電圧を 0 から上げていく時間 [s]
const int16_t TRAJ_TRIGGER_COUNTS = {V4['trigger_counts']};   // 直前 20 ms の左右の合計カウントがこの数だけ減ったら切り替える（{-speed:.3f} m/s）
const float trajV[TRAJ_N] PROGMEM = {{
  {body}
}};
''', encoding='utf-8', newline='\n')


def main():
    V = np.loadtxt(HERE / 'swingup_v5.csv', delimiter=',', skiprows=1)[:, 1]
    write_header(V)
    v5 = dict(V4, traj=V)
    t = np.arange(len(V)) * DT
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.8))
    ax[0].plot(t, V4['traj'], color=ORANGE, ls='--', lw=2, label='v4')
    ax[0].plot(t, V, color=BLUE, lw=2, label='v5')
    ax[0].axhline(7, color=SUB, lw=1, ls=':')
    ax[0].set(title='起き上がりの電圧 V [V]', ylim=(-4, 9))
    for f, color in ((1.0, BLUE), (0.8, SUB)):
        for i, p in enumerate(json.loads((HERE / 'simple_params.json').read_text())):
            X, _ = play(with_power(p, f), **v5)
            ax[1].plot(np.arange(len(X)) * DT, np.degrees(X[:, 1]), color=color, lw=1.3, label=f'モータの力 {f:g} 倍（値の組 5 つ）' if i == 0 else None)
    ax[1].set_title('簡略モデル：v5 の角度 θ [deg]')
    for name, tr, color, ls in (('v4', V4, ORANGE, '--'), ('v5', v5, BLUE, '-')):
        s = S.simulate(Params(**S.DEC), **tr)
        i = s['i0']
        on = s['N'][i:i + 61] > 0.5
        mu = np.max(np.abs(s['F'][i:i + 61][on]) / s['N'][i:i + 61][on])
        ax[2].plot(s['t'][i:], s['th'][i:], color=color, ls=ls, lw=2, label=f'{name}（必要な摩擦係数 {mu:.2f}）')
        print(f'{name}：詳しいモデルでの角度 ' + '、'.join(f"{x} s {s['th'][i + round(x / DT)]:.0f}" for x in (0.1, 0.2, 0.3, 0.4, 0.5)) + f' deg、必要な摩擦係数の最大 {mu:.2f}')
    ax[2].set_title('詳しいモデル：角度 θ [deg]（充電後）')
    for a in ax[1:]:
        a.axhline(EQ, color=SUB, lw=1, ls=':')
        a.set(xlim=(0, 0.5), ylim=(-32, 130))
    for a in ax:
        a.set_xlabel('起き上がりに切り替えてからの時刻 [s]')
        a.legend(loc='upper right' if a is ax[0] else 'upper left')
    fig.tight_layout()
    fig.savefig(HERE / 'swingup_v5.png', dpi=140)
    print('保存: SwingupRunup_v5/trajectory5.h, swingup_v5.png')


if __name__ == '__main__':
    main()
