"""BacklashTest の記録から、ギアの遊びを求める。

使い方: python analyze_backlash.py [記録のファイル]（省略すると backlash_log_01.txt）
必要なもの: numpy, scipy, matplotlib

考え方（角度は車輪軸に換算、0 は遊びの真ん中）
    歯を押している間の角度は  h(V) = ±( b/2 + B*|V| )      b：遊び、B：1 V あたりのねじれ
    振動を重ねても摩擦 f が残るので、モータはすぐには動かない。
        電圧を上げるとき：角度が h(V - f_up) より小さくなったら、そこまで進む
        電圧を下げるとき：角度が h(V + f_down) より大きくなったら、そこまで戻る
        その間は止まったまま（図の水平な部分）
    この動きを計算して記録に合わせ、b, B, f_up, f_down を求める。

注意：この値は小さめに出やすい。歯の隙間が、摩擦のかかる場所より車輪側にあると、
      仮想データでは正解の 0.2〜0.9 倍（多くは 0.5〜0.8 倍）になった。
      逆に、ねじれが「小さい力では柔らかく、大きい力では硬い」場合は、0.2〜0.3° ほど大きめに出る。
"""
import re
import sys
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'simulation'))
from plot_style import plt

CPR = 1778.0
DEG = 360 / CPR                          # 1 カウントあたりの車輪の角度 [°]
NAME = {'L': '左', 'R': '右'}
ORANGE, BLUE, INK, SUB, GRID, LOG = '#f47230', '#257de0', '#191919', '#666666', '#e6e6e6', '#a8a8a8'


def read_sets(paths):
    sets = []
    for path in paths:
        cur = None
        for line in Path(path).read_text(encoding='utf-8-sig', errors='replace').splitlines():
            line = re.sub(r'^\d\d:\d\d:\d\d\.\d+ -> ', '', line.strip())     # シリアルモニタの時刻を消す
            if line == '[backlash]':
                cur = dict(rows=[], wheel='?', no='?')
            elif cur is None:
                continue
            elif line.startswith('# set='):
                cur['no'], cur['wheel'] = re.search(r'set=(\d+) wheel=(\w)', line).groups()
            elif line.startswith('# v_max='):
                v_max, ramp = re.search(r'v_max=([\d.]+) ramp=([\d.]+)', line).groups()
                cur['cycle'] = 4 * float(v_max) / float(ramp)                # 1 往復の時間 [s]
            elif line.startswith('['):
                n = int(re.search(r'lines=(\d+)', line).group(1))
                label = f"{NAME.get(cur['wheel'], '?')} 測定 {cur['no']}"
                if n != len(cur['rows']):
                    print(f"注意: {label} の行が {n - len(cur['rows'])} 行足りません（コピーの抜け）")
                if line.startswith('[end]'):
                    sets.append(cur)
                else:
                    print(f"注意: {label} は{'中止された' if 'abort' in line else '車輪が動いた'}ので使いません")
                cur = None
            elif re.match(r'^-?[\d.]+,-?[\d.]+,-?\d+$', line):
                cur['rows'].append([float(v) for v in line.split(',')])
    return sets


def play(v, b, B, f_up, f_down):
    """摩擦と遊びを含む、モータ側の角度 [カウント]"""
    def h(u):
        return np.sign(u) * b / 2 * np.minimum(1, np.abs(u) / 0.03) + B * u
    low, high = h(v - f_up), h(v + f_down)
    x, out = 0.0, np.empty_like(v)
    for i in range(len(v)):
        x = min(max(x, low[i]), high[i])
        out[i] = x
    return out


def fit(t, v, c, use, b_fix=None):
    # 固定のゆるみで基準の位置がずれる分（中心 + ずれ*t）も同時に合わせる
    A = np.column_stack([np.ones_like(t), t])

    def calc(p):
        x = play(v, p[0] if b_fix is None else b_fix, *p[1:])
        q = np.linalg.lstsq(A[use], (c - x)[use], rcond=None)[0]
        return x, A @ q, q
    best = None
    for b0 in (1, 5, 9):
        for f0 in (0.3, 0.8):
            r = least_squares(lambda p: (c - sum(calc(p)[:2]))[use], [b0, 7, f0, f0], diff_step=1e-2,
                              bounds=([0, 0.2, 0, 0], [40, 20, 2, 2]), x_scale=[5, 3, 0.5, 0.5])
            if best is None or r.cost < best.cost:
                best = r
    return best.x, calc(best.x), np.sqrt(2 * best.cost / use.sum())


def analyze(s):
    d = np.array(s['rows'])
    t, v, c = d[:, 0] / 1000, d[:, 1], d[:, 2]
    use = t >= s['cycle'] / 2                                  # 最初の半往復は、始めの位置の影響があるので使わない
    p, (x, base, q), rms = fit(t, v, c, use)
    rms0 = fit(t, v, c, use, b_fix=0.0)[2]                     # 遊びがないとした場合のずれ
    each = [fit(t, v, c, (t >= k * s['cycle']) & (t < (k + 1) * s['cycle']))[0][0] for k in (1, 2)]
    return dict(v=v, use=use, rec=c - base, x=x, b=p[0], B=p[1], f=p[2:], each=each, rms=rms, rms0=rms0,
                drift=q[1] * t[-1])


def main():
    files = sys.argv[1:] or [HERE / 'backlash_log_01.txt']
    sets = read_sets(files)
    if not sets:
        raise SystemExit('使える [backlash] の記録が見つかりません')
    cols = min(3, len(sets))
    rows = int(np.ceil(len(sets) / cols))
    fig, axes = plt.subplots(rows, cols, figsize=(4.6 * cols, 3.9 * rows), squeeze=False)
    for a in axes.ravel()[len(sets):]:
        a.set_visible(False)
    res = {}
    for s, a in zip(sets, axes.ravel()):
        r = analyze(s)
        res.setdefault(s['wheel'], []).append(r)
        name, color = f"{NAME.get(s['wheel'], '?')} 測定 {s['no']}", ORANGE if s['wheel'] == 'L' else BLUE
        print(f"{name}: 遊び {r['b'] * DEG:.2f}°（往復ごと {', '.join(f'{e * DEG:.2f}' for e in r['each'])}°）、"
              f"ねじれ 1 V あたり {r['B'] * DEG:.2f}°、残った摩擦 上げ {r['f'][0]:.2f} V / 下げ {r['f'][1]:.2f} V、"
              f"ずれ {r['rms']:.2f} カウント（遊び 0 なら {r['rms0']:.2f}）")
        if abs(r['drift']) > 5:
            print(f"    注意: 測定中に基準の位置が {r['drift']:+.0f} カウント動いています（固定がゆるい可能性）")
        if r['rms0'] < 1.1 * r['rms']:
            print('    注意: 遊び 0 でもほぼ同じくらい合うので、この回だけでは遊びの有無を決められません')
        u = r['use']
        a.plot(r['v'][u], r['rec'][u] * DEG, color=LOG, lw=0.8, label='記録')
        a.plot(r['v'][u], r['x'][u] * DEG, color=color, lw=2, label='計算')
        a.set_title(f"{name}：遊び {r['b'] * DEG:.2f}°", loc='left', fontsize=11)
        a.set(xlabel='電圧（振動を除く）[V]', ylabel='モータ側の角度（車輪軸換算）[°]')
        a.grid(color=GRID)
        a.set_axisbelow(True)
        a.legend(frameon=False, fontsize=8, loc='upper left')
    print('\n=== まとめ ===')
    for w in sorted(res):
        b = np.array([r['b'] for r in res[w]]) * DEG
        print(f"{NAME.get(w, '?')}: 遊び {b.mean():.2f}°（{np.radians(b.mean()):.4f} rad）、測定 {len(b)} 回の範囲 "
              f"{b.min():.2f}〜{b.max():.2f}°")
    print('この値は小さめに出やすいです（理由はこのファイルの先頭の注意）')
    fig.tight_layout()
    out = HERE / Path(__file__).with_suffix('.png').name
    fig.savefig(out, dpi=130)
    print(f'図を保存: {out.name}')


if __name__ == '__main__':
    main()
