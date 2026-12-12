"""詳しいモデル（model.py）で起き上がりを計算する。実機の記録と、実機に流した電圧の読み込みもここで行う。"""
import re
from pathlib import Path
import numpy as np
from model import Params, encoder_angle, encoder_lr, rest_state, solve_accel, slip_speed, step, yaw_angle

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                            # 07_swingup_refined_model
RUN06 = ROOT.parent / '06_swingup_runup/SwingupRunup'
DT_CTRL = 0.005                               # 制御周期 [s]
N_SUB = 50                                    # 1 制御周期を何分割して積分するか（0.1 ms）
CPR = 1778.0                                  # エンコーダのカウント数（車輪 1 回転）
OMEGA_TRIGGER = -0.55 / 0.04                  # 06 の実験で、起き上がりに切り替えた車輪の角速度 [rad/s]
SYNC_GAIN, SYNC_MAX = 0.009, 0.8              # 左右の合わせ込み（v4、v5 の実機のプログラムと同じ値）

# ---------------------------------------------------------------------
# モデルの値の組
# ---------------------------------------------------------------------
PLAN = dict(Ir=0.0, mu=1.0, mu_tip=0.1)       # 06 で軌道を計画したときの値（回転子の慣性なし）

# 10 月のロボット。重心の向きは起き上がりの記録、遊びとねじれは BacklashTest、ほかは床の記録 6 回
# （06 の助走ありの 3 回と、05 の SwingupFloorStart の 3 回）に合わせた値。mu と mu_tip は測定値ではない
OCT_FLOOR = dict(alpha=np.radians(11.4), gap=0.014, K_gear=2.7, C_gear=0.020, k=0.035, Ir=6.6e-4,
                 V0=0.74, V0_rev=0.95, w_fric=0.1, mu=1.0, mu_tip=0.1)
OCT_DESK = dict(OCT_FLOOR, mu=0.68)           # 机（代表の値）
DESK_MU = (0.68, 0.64, 0.70)                  # 机の 1〜3 回目それぞれに合う mu

# 12 月のロボット（左の駆動系が弱った状態、充電した電池）。dV0 と dV0_rev は左右の摩擦の差の半分
DEC = dict(alpha=np.radians(11.4), gap=0.014, K_gear=2.598, C_gear=0.0475, k=0.0385, Ir=7.84e-4,
           V0=0.968, V0_rev=1.199, w_fric=0.1, mu=1.0, mu_tip=0.1, lr=True, dV0=0.15, dV0_rev=0.16)


def with_power(cond, f):
    """モータの力を f 倍にした値の組。摩擦のトルクと回転子の慣性は変えない（摩擦は電圧で表しているので 1/f 倍になる）"""
    return dict(cond, k=cond['k'] * f, **{n: cond[n] / f for n in ('V0', 'V0_rev', 'dV0', 'dV0_rev') if n in cond})


LOW = 1 / 1.1                                 # 充電する前（電池 約 8.1 V）のモータの力。充電した後を 1 とする
DEC_LOW = with_power(DEC, LOW)


def vary(cond, rng):
    """実機の回ごとのばらつきを入れた値の組（幅は、試験の結果と見積もり）"""
    c = dict(cond, V0=cond['V0'] + rng.uniform(-0.1, 0.1), V0_rev=cond['V0_rev'] + rng.uniform(-0.12, 0.12),
             gap=rng.uniform(0.005, 0.021), alpha=cond['alpha'] + np.radians(rng.uniform(-1, 1)))
    if c.get('lr'):
        c.update(dV0=c['dV0'] + rng.uniform(-0.1, 0.1), dV0_rev=c['dV0_rev'] + rng.uniform(-0.1, 0.1))
    return c


# ---------------------------------------------------------------------
# 実機に流した電圧と、実機の記録
# ---------------------------------------------------------------------
def load_voltage(path):
    """trajectory*.h から電圧の列を読む"""
    body = re.search(r'trajV\[.*?\{(.*?)\}', path.read_text(encoding='utf-8'), re.S).group(1)
    return np.array([float(v) for v in re.findall(r'-?\d+\.\d+', body)])


def load_header(path, sync=0.0):
    """v3 以降の trajectory*.h を読む。simulate(p, **load_header(...)) のように使う"""
    text = path.read_text(encoding='utf-8')
    value = lambda name: float(re.search(name + r' = (-?[\d.]+);', text).group(1))
    return dict(traj=load_voltage(path), v_runup=value('TRAJ_V_RUNUP'), ramp=value('TRAJ_RAMP_S'),
                trigger_counts=int(value('TRAJ_TRIGGER_COUNTS')), sync=sync)


TRAJ = {'v2': dict(traj=load_voltage(RUN06 / 'trajectory2.h'), v_runup=-6.5, ramp=0.0, trigger_counts=0, sync=0.0),
        'v3': load_header(ROOT / 'records/trajectory3.h'),
        'v4': load_header(ROOT / 'records/trajectory4.h', SYNC_GAIN),
        'v5': load_header(ROOT / 'SwingupRunup_v5/trajectory5.h', SYNC_GAIN)}
FLOOR = [RUN06 / f'SwingupRunup_000{i}.txt' for i in (1, 2, 3)]
DESK = [RUN06 / f'SwingupRunup_OnDesk_000{i}.txt' for i in (1, 2, 3)]
# 12 月の記録：（軌道、電池）→ ファイル
DEC_LOGS = {('v2', '充電前'): [ROOT / f'records/SwingupRunup_v2_000{i}.txt' for i in (1, 2, 3)],
            ('v2', '充電後'): [ROOT / f'records/SwingupRunup_v2_010{i}.txt' for i in (1, 2, 3)],
            ('v3', '充電前'): [ROOT / f'records/SwingupRunup_v3_000{i}.txt' for i in (1, 2, 3)],
            ('v4', '充電後'): [ROOT / f'records/SwingupRunup_v4_000{i}.txt' for i in (1, 2, 3)],
            ('v5', '充電後'): [ROOT / f'SwingupRunup_v5/SwingupRunup_v5_000{i}.txt' for i in (1, 2, 3)]}


def load_log(path):
    """実機の記録を読む。t [s]、th [deg]、cL・cR：左右のカウント、w_angle：起き上がり開始からの車輪の回転角（車体基準）[rad]、
    runup_ms：助走の時間、batt：電池電圧 [V]"""
    lines = [re.sub(r'^[\d:.]+ -> ', '', line) for line in path.read_text(encoding='utf-8').splitlines()]   # 先頭の受信時刻を除く
    d = np.array([[float(v) for v in line.split(',')] for line in lines if re.match(r'^[\d.]+(,-?[\d.]+){5}$', line)])
    head = dict(line[2:].split('=') for line in lines if line.startswith('# ') and '=' in line)
    return dict(t=d[:, 0], th=d[:, 1], cL=d[:, 2], cR=d[:, 3], w_angle=(d[:, 2] + d[:, 3]) / 2 * 2 * np.pi / CPR,
                runup_ms=float(head['runup_ms']), batt=float(head['battery_mV']) / 1000)


# ---------------------------------------------------------------------
# 計算
# ---------------------------------------------------------------------
def simulate(p, traj, v_runup, ramp, trigger_counts, sync=0.0, runup=True, v0=-0.55, t_end=0.5, th_stop=np.radians(150)):
    """起き上がりを計算する。t = 0 は、助走から起き上がりに切り替えた時刻。

    traj : 起き上がりの電圧の列（5 ms ごと）
    v_runup、ramp : 助走の電圧 [V] と、0 からその電圧まで上げる時間 [s]
    trigger_counts : 切り替えの判定。0 なら 06 と同じ（10 ms ごとの平均の速さ）。
                     > 0 なら、5 ms ごとに、直前 20 ms の左右の合計カウントの変化が -trigger_counts 以下になったら切り替え
    sync : 左右の合わせ込みのゲイン [V/カウント]（0：なし）
    runup=False : 助走を計算せず、速さ v0 で転がっている状態から始める（06 の計画と同じ条件）
    """
    X = rest_state(p)
    if not runup:
        X[4], X[7] = v0, v0 / p.r
        if p.K_gear > 0:
            X[9] = v0 / p.r                   # モータも同じ速さで回っている
    start, ang0 = encoder_lr(X, p), encoder_angle(X, p)
    sigma, h, rows = 0, DT_CTRL / N_SUB, []
    count_lr = lambda: [np.trunc((a - b) * CPR / (2 * np.pi)) for a, b in zip(encoder_lr(X, p), start)]

    def record(t, V):
        F, N = solve_accel(X, V, p, sigma)[4:6]
        if sigma == 0 and abs(F) > p.mu * N:
            F = np.sign(F) * p.mu * N         # この瞬間に滑り始める
        rows.append([t, *X[:8], V, F, N, slip_speed(X, p), encoder_angle(X, p), np.degrees(yaw_angle(X, p)), *count_lr()])

    def advance(V):
        nonlocal X, sigma
        cL, cR = count_lr()
        u = float(np.clip(sync * (cL - cR), -SYNC_MAX, SYNC_MAX))
        for _ in range(N_SUB):
            X, sigma = step(X, V, h, p, sigma, u)

    n_run = 0
    if runup:
        prev, hist = 0.0, []
        while True:
            if trigger_counts > 0:
                hist.append(sum(count_lr()) if p.lr else np.trunc(2 * (encoder_angle(X, p) - ang0) * CPR / (2 * np.pi)))
                if n_run >= 4 and hist[-1] - hist[-5] <= -trigger_counts:
                    break
            elif n_run % 2 == 0:
                ang = np.trunc((encoder_angle(X, p) - ang0) * CPR / (2 * np.pi)) * (2 * np.pi / CPR)
                if n_run > 0 and (ang - prev) / (2 * DT_CTRL) <= OMEGA_TRIGGER:
                    break
                prev = ang
            if n_run * DT_CTRL >= 0.6:
                raise RuntimeError('助走が 0.6 s 以内に目標の速さに届かない')
            V = v_runup * (min(1.0, (n_run + 1) * DT_CTRL / ramp) if ramp > 0 else 1.0)
            record(n_run * DT_CTRL, V)
            advance(V)
            n_run += 1
        for row in rows:
            row[0] -= n_run * DT_CTRL
    for i in range(int(round(t_end / DT_CTRL)) + 1):
        V = traj[i] if i < len(traj) else 0.0
        record(i * DT_CTRL, V)
        if X[2] > th_stop:
            break
        advance(V)
    out = dict(zip(['t', 'x', 'z', 'th', 'psi', 'dx', 'dz', 'dth', 'dpsi', 'V', 'F', 'N', 'slip', 'enc', 'yaw', 'cL', 'cR'], np.array(rows).T))
    i0 = int(np.argmin(np.abs(out['t'])))
    out['th'] = np.degrees(out['th'])
    out.update(w_angle=out['enc'] - out['enc'][i0], i0=i0, runup_s=n_run * DT_CTRL, p=p)
    return out


def rms_error(sim, log, t_max=0.3):
    """実機の角度との差の二乗平均 [deg]（0 から t_max まで）"""
    m = log['t'] <= t_max + 1e-9
    return np.sqrt(np.mean((np.interp(log['t'][m], sim['t'], sim['th']) - log['th'][m])**2))


def peak(d):
    """t >= 0 での最大の角度 [deg]"""
    return d['th'][d['t'] >= -1e-9].max()
