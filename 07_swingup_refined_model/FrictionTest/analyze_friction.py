"""FrictionTest の記録を解析する。

使い方: python analyze_friction.py [記録のファイル]（省略すると friction_log_01.txt）
        （試験ごとにファイルを分けたときは、名前を続けて書く）
必要なもの: numpy, matplotlib, scipy

摩擦は「電圧に直した値」Vf [V] で表す（モデルの V0 にあたる）。車輪 1 つの式は
    V = Ke*w + Ke*T*dw/dt + Vf        w：角速度、T：時定数
注意：速度に比例する摩擦は Ke の中に含まれ、この試験では分けられない。
"""
import re
import sys
from pathlib import Path
import numpy as np
from scipy.optimize import curve_fit
from scipy.signal import savgol_filter

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'simulation'))
from plot_style import plt

CPR, SPEED_MAX, DT = 1778.0, 300, 0.01
ORANGE, BLUE, INK, SUB, GRID = '#f47230', '#257de0', '#191919', '#666666', '#e6e6e6'
WHEELS = (('左', 0, ORANGE, 's'), ('右', 1, BLUE, 'o'))
ORDERS = np.arange(0.5, 8.001, 0.004)      # 調べる周期（車輪 1 回転あたりの回数）


def read_sections(paths):
    """記録を [track]・[break]・[speed] に分ける。行の抜けも調べる"""
    out = {}
    for path in paths:
        name, rows, meta = None, [], []
        for line in Path(path).read_text(encoding='utf-8-sig', errors='replace').splitlines():
            line = re.sub(r'^\d\d:\d\d:\d\d\.\d+ -> ', '', line.strip())     # シリアルモニタの時刻を消す
            if line in ('[track]', '[break]', '[speed]'):
                name, rows, meta = line[1:-1], [], []
            elif line.startswith(('[end]', '[abort]')) and name:
                n = int(re.search(r'lines=(\d+)', line).group(1))
                if n != len(rows):
                    print(f'注意: [{name}] の行が {n - len(rows)} 行足りません（コピーの抜け）')
                if line.startswith('[abort]'):
                    print(f'注意: [{name}] は途中で中止された記録です')
                out.setdefault(name, []).append((rows, meta))
                name = None
            elif name and line.startswith('#'):
                if 'encoder_error' in line:
                    print(f'注意: [{name}] の間にエンコーダの読み落としがありました')
                meta.append(line)
            elif name and re.match(r'^[-\dLRud]', line) and ',' in line and not line.startswith('run'):
                rows.append(line.split(','))
        if name:
            print(f'注意: [{name}] に [end] がありません。使わずに進みます')
    return out


# ---------------------------------------------------------------------
def analyze_speed(sections, ax):
    print('\n=== 試験 3：速度による変化（整数回転の平均）===')
    rows = [r for rs, _ in sections for r in rs]
    order = np.array([r[0] for r in rows])
    d = np.array([[float(v) for v in r[1:]] for r in rows])
    V = d[:, 1]
    res = {}
    for name, i, color, mk in WHEELS:
        w, rev = d[:, 2 + i], d[:, 4 + i]
        for sign in (1, -1):
            m = (np.sign(V) == sign) & (rev > 0)
            fast = m & (np.abs(w) > 4)
            if fast.sum() < 3:
                print(f'  {name} 向き{sign:+d}: 回った点が少なく、求められません')
                continue
            Ke, V0 = np.polyfit(np.abs(w[fast]), np.abs(V[fast]), 1)
            vf = np.abs(V) - Ke * np.abs(w)
            res[name, sign] = (Ke, V0)
            stuck = '、'.join(f'{v:.1f} V' for v in np.unique(np.abs(d[(np.sign(V) == sign) & (rev == 0), 0])))
            hys = np.mean(vf[m & (order == 'u')]) - np.mean(vf[m & (order == 'd')])
            print(f'  {name} 向き{sign:+d}: Ke = {Ke:.4f} V·s/rad、Vf = {V0:.3f} V（4 rad/s 以上、ばらつき '
                  f'{np.std(vf[fast]):.3f}）、上りと下りの差 {hys:+.3f} V'
                  + (f'、1 回転できなかった電圧 {stuck}' if stuck else ''))
            slow = m & (np.abs(w) <= 4)
            if slow.any():
                print('      低速での Vf:', '  '.join(f'{abs(a):.1f} rad/s: {b:.2f}' for a, b in
                                                 sorted(zip(w[slow], vf[slow]), key=lambda q: abs(q[0]))))
            s = np.argsort(np.abs(w[m]))
            ax.plot(np.abs(w[m])[s], vf[m][s], mk + ('-' if sign > 0 else ':'), color=color, lw=1.5, ms=5,
                    mfc=color if sign > 0 else 'white', label=f"{name}（{'起き上がり方向' if sign > 0 else '逆向き'}）")
    ax.set(title='① 速度', xlabel='角速度の大きさ [rad/s]', ylabel='摩擦の電圧 Vf [V]')
    return res


# ---------------------------------------------------------------------
def analyze_break(sections, ax, pos_effect):
    """pos_effect：試験 1 で求めた回転位置の影響（同じ電源 ON の間に測った記録のときだけ正しい）"""
    print('\n=== 試験 2：動き出す電圧と止まる電圧（静止摩擦と、止まる直前の摩擦）===')
    print('  （止まる電圧は、速度が落ちる遅れのため 0.05 V ほど小さめに出る）')
    rows = [r for rs, _ in sections for r in rs]
    for name, i, color, mk in WHEELS:
        d = np.array([[float(v) for v in r[1:]] for r in rows if r[0] == 'LR'[i]])
        ok = d[:, 1] >= 0
        if (~ok).any():
            print(f'  {name}: {np.sum(~ok)} 回は、上限の電圧でも動かなかった')
        d = d[ok]
        dwell = np.unique(d[:, 0])
        for dw in dwell:
            b, s = d[d[:, 0] == dw, 1], d[d[:, 0] == dw, 2]
            print(f'  {name} 停止 {dw / 1000:4.0f} s: 動き出し {b.mean():.2f} ± {b.std(ddof=1) if len(b) > 1 else 0:.2f} V、'
                  f'停止 {s.mean():.2f} ± {s.std(ddof=1) if len(s) > 1 else 0:.2f} V（{len(b)} 回）')
        if len(dwell) > 1:
            x = np.log10(d[:, 0] / 1000 + d[:, 1] / 0.5)       # 電圧を上げていく間（0.5 V/s）も止まっている
            cols, note = [x, np.ones_like(x)], ''
            if name in pos_effect:
                e = pos_effect[name](d[:, 3] * 2 * np.pi / CPR)
                if np.std(e) > 0.01:
                    cols.append(e)
                    note = '、回転位置の影響を除いた値'
            A = np.column_stack(cols)
            c, *_ = np.linalg.lstsq(A, d[:, 1], rcond=None)
            r = d[:, 1] - A @ c
            err = 2 * np.sqrt(r @ r / (len(r) - len(c)) * np.linalg.inv(A.T @ A)[0, 0])
            print(f'  {name} 止まっている時間が 10 倍になると、動き出しの電圧は {c[0]:+.2f} ± {err:.2f} V'
                  + ('（差があるとは言えない' if abs(c[0]) < err else '（差がある') + note + '）')
        jit = 1 + 0.04 * (i - 0.5)
        ax.plot(d[:, 0] / 1000 * jit, d[:, 1], mk, color=color, ms=6, label=f'{name}：動き出し')
        ax.plot(d[:, 0] / 1000 * jit, d[:, 2], mk, color=color, ms=6, mfc='white', label=f'{name}：停止')
    ax.set(title='② 動き出し・停止', xlabel='止まっていた時間 [s]', ylabel='電圧 [V]', xscale='log')
    ax.set_xticks(dwell / 1000, [f'{q / 1000:g}' for q in dwell])
    ax.minorticks_off()


# ---------------------------------------------------------------------
def load_track(sections, i):
    """1 回ごとに、位置・角速度・角加速度・電圧を 10 ms 間隔で求める"""
    runs = []
    for rows, meta in sections:
        speed = {int(a): int(b) for a, b in re.findall(r'run=(\d+) speed=(-?\d+)', '\n'.join(meta))}
        d = np.array([[float(v) for v in r] for r in rows])
        for n in np.unique(d[:, 0]):
            q = d[d[:, 0] == n]
            t0 = q[:, 1] * 1e-4
            t = np.arange(0, t0[-1], DT)
            ph = np.interp(t, t0, q[:, 2 + i]) * 2 * np.pi / CPR
            V = np.interp(t, t0, q[:, 4]) / 1000 * speed[int(n)] / SPEED_MAX
            V = np.full_like(V, V[20:].mean())                 # 電池電圧の読みの雑音を消す
            runs.append(dict(t=t, ph=ph, V=V, w=savgol_filter(ph, 11, 2, deriv=1, delta=DT),
                             dw=savgol_filter(ph, 11, 2, deriv=2, delta=DT)))
    return runs


def motor_constants(runs):
    """Ke：回ごとの平均の速度と電圧の傾き。T：回し始めの動き（3.5 V 以上の回）から求めた時定数の平均"""
    w = [np.abs(r['w'][r['t'] > 1]).mean() for r in runs]
    Ke = np.polyfit(w, [abs(r['V'][0]) for r in runs], 1)[0]

    def angle(t, w, T, t0):                  # t0：ギアの遊びを詰める間の遅れ
        q = np.maximum(t - t0, 0)
        return w * (q - T * (1 - np.exp(-q / T)))
    Ts = []
    for r in runs:
        if abs(r['V'][0]) > 3.5:
            m = r['t'] < 0.35
            c, _ = curve_fit(angle, r['t'][m], np.abs(r['ph'] - r['ph'][0])[m], p0=[abs(r['w'][30]), 0.03, 0.005],
                             bounds=([0, 0.003, 0], [40, 0.2, 0.05]))
            Ts.append(c[1])
    return Ke, np.mean(Ts), np.std(Ts)


def friction_samples(runs, Ke, T):
    """起き上がり方向の回をつなげる。戻り値：時刻、車輪の角度、回の番号、Vf"""
    out = []
    for n, r in enumerate(q for q in runs if q['V'][0] > 0):
        m = (r['t'] >= 0.1) & (r['t'] <= r['t'][-1] - 0.06)
        out.append(np.column_stack([r['t'], r['ph'], np.full_like(r['t'], n), r['V'] - Ke * (r['w'] + T * r['dw'])])[m])
    return np.vstack(out).T


def track_fit(data, tau, orders):
    """Vf = (回ごとの一定値) + S*exp(-t/tau) + Σ(a cos + b sin)(次数×車輪の角度) を最小二乗で解く"""
    t, ph, run, vf = data
    n = int(run.max()) + 1
    cols = [(run == k).astype(float) for k in range(n)]
    cols.append(np.exp(-t / tau) if tau else np.zeros_like(t))
    for o in orders:
        cols += [np.cos(o * ph), np.sin(o * ph)]
    A = np.column_stack(cols)
    c, *_ = np.linalg.lstsq(A, vf, rcond=None)
    return c[:n], c[n], c[n + 1:], vf - A @ c


def amplitude(ph, r):
    """周期（ORDERS）ごとの、r の変動の振幅"""
    return np.array([2 * abs(np.mean(r * np.exp(-1j * o * ph))) for o in ORDERS])


def analyze_track(sections, ax_time, ax_order):
    print('\n=== 試験 1：回し始めてからの時間と、車輪の回転位置による変化 ===')
    top, found = 0.1, {}        # found：回転位置 [rad] → Vf の変動 [V]
    for name, i, color, mk in WHEELS:
        runs = load_track(sections, i)
        Ke, T, sT = motor_constants([r for r in runs if r['V'][0] > 0])
        data = friction_samples(runs, Ke, T)
        t, ph, run, vf = data
        taus = np.geomspace(0.08, 2.5, 20)
        sse = lambda tau, od: np.sum(track_fit(data, tau, od)[3]**2)

        def refine(tau, orders):
            for step in (0.01, 0.002, 0.0005):
                for j in range(len(orders)):
                    cand = orders[j] + step * np.arange(-5, 6)
                    orders[j] = min(cand, key=lambda o: sse(tau, orders[:j] + [o] + orders[j+1:]))
            return min(taus, key=lambda q: sse(q, orders)), orders

        # 位置の周期を、残りの誤差が最も減るものから順に 5 つまで選ぶ。そのたびに時間の減衰 tau も選び直す
        orders = []
        tau = min(taus, key=lambda q: sse(q, []))
        for _ in range(5):
            amp = amplitude(ph, track_fit(data, tau, orders)[3])
            for o in orders:                                   # すでに選んだ周期のすぐ隣は選ばない
                amp[np.abs(ORDERS - o) < 0.1] = 0
            before = sse(tau, orders)
            new_tau, new_orders = refine(tau, orders + [ORDERS[np.argmax(amp)]])
            cc = track_fit(data, new_tau, new_orders)[2][-2:]
            # 誤差がほとんど減らないか、振幅が 0.01 V より小さければ終わり
            if sse(new_tau, new_orders) > 0.96 * before or np.hypot(*cc) < 0.01:
                break
            tau, orders = new_tau, new_orders
        offs, S, c, res = track_fit(data, tau, orders)
        rms = lambda x: np.sqrt(np.mean(x**2))
        none, only_t = rms(track_fit(data, None, [])[3]), rms(track_fit(data, tau, [])[3])
        only_p = rms(track_fit(data, None, orders)[3])
        print(f'  {name}: Ke = {Ke:.4f} V·s/rad、時定数 T = {T * 1000:.0f} ± {sT * 1000:.0f} ms')
        fwd = [r for r in runs if r['V'][0] > 0]
        print('      回ごとの Vf：' + '、'.join(f"{r['V'][0]:.1f} V: {o:.2f}" for r, o in zip(fwd, offs))
              + f'  （平均 {offs.mean():.2f}、ばらつき {offs.std(ddof=1):.2f} V）')
        if rms(res) < 0.95 * only_p and abs(S) > 0.03:
            print(f'      時間：回し始めは {S:+.2f} V 変わり、約 {tau:.2f} s の時定数で落ち着く')
        else:
            print('      時間：はっきりした変化は見つからない')
        print('      位置：' + ('、'.join(f'1 回転に {o:.3f} 回・振幅 ±{np.hypot(*c[2*j:2*j+2]):.2f} V'
                                        for j, o in enumerate(orders)) or 'はっきりした周期は見つからない'))
        print(f'      1 回の中のばらつき (rms) {none:.3f} V → 時間を除くと {only_t:.3f}、位置を除くと {only_p:.3f}、'
              f'両方除くと {rms(res):.3f} V')
        found[name] = lambda q, c=c, od=tuple(orders): sum(
            c[2*j] * np.cos(o * q) + c[2*j + 1] * np.sin(o * q) for j, o in enumerate(od)) + 0 * q

        # 時間の図：位置の影響を引いた Vf を、時刻ごとに平均する
        clean = vf - found[name](ph)
        tt = np.round(t / DT).astype(int)
        ut = np.array([k for k in np.unique(tt) if k * DT <= 2.0])
        ax_time.plot(ut * DT, [clean[tt == k].mean() for k in ut], color=color, lw=1, alpha=0.45)
        ax_time.plot(ut * DT, offs.mean() + S * np.exp(-ut * DT / tau), color=color, lw=2, label=name)
        amp = amplitude(ph, track_fit(data, tau, [])[3])       # 位置の図：周期ごとの振幅
        top = max(top, max(amp))
        ax_order.plot(ORDERS, amp, color=color, lw=2, label=name)
    ax_time.set(title='③ 回し始めてからの時間（位置の影響を除いた）', xlabel='時刻 [s]', ylabel='摩擦の電圧 Vf [V]')
    ax_order.set(title='④ 回転位置（周期ごとの変動の大きさ）', xlabel='車輪 1 回転あたりの回数', ylabel='振幅 [V]',
                 ylim=(0, top * 1.35))
    return found


def main():
    files = sys.argv[1:] or [HERE / 'friction_log_01.txt']
    sec = read_sections(files)
    if not sec:
        raise SystemExit('[track]・[break]・[speed] の記録が見つかりません')
    fig, axes = plt.subplots(2, 2, figsize=(12, 8.5))
    ax = axes.ravel()
    if 'speed' in sec:
        analyze_speed(sec['speed'], ax[0])
    found = analyze_track(sec['track'], ax[2], ax[3]) if 'track' in sec else {}
    if 'break' in sec:
        analyze_break(sec['break'], ax[1], found)
    for a in ax:
        if not a.lines:
            a.set_visible(False)
            continue
        a.grid(color=GRID); a.set_axisbelow(True)
        if a is not ax[3]:
            a.set_ylim(0, a.get_ylim()[1] * 1.3)
        a.legend(frameon=False, fontsize=9, ncols=2, loc='upper right')
    fig.tight_layout()
    out = HERE / Path(__file__).with_suffix('.png').name
    fig.savefig(out, dpi=140)
    print(f'\n図を保存: {out.name}')


if __name__ == '__main__':
    main()
