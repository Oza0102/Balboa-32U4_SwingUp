"""詳しいモデルから要素を 1 つずつ外したり変えたりして、10 月の床の記録との差がどう変わるかを調べる。

ほかの値は合わせ直さない。記録は、06 の助走ありの 3 回と、05 の助走なし（SwingupFloorStart）の 3 回。
"""
import re
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from model import Params, rest_state, step
from simulate import DT_CTRL, FLOOR, N_SUB, OCT_FLOOR, ROOT, TRAJ, load_log, peak, rms_error, simulate

FLOORSTART = ROOT.parent / '05_identification/SwingupFloorStart'
RA, KT, KE = 3.75, 0.194, 0.264                   # SwingupFloorStart.ino が、トルクを電圧に直すのに使った値
K, KE_REAL, I1 = 0.0217, 0.351, 4.5e-5
T_ROT = (OCT_FLOOR['Ir'] + I1) / (2 * OCT_FLOOR['k'] * KE_REAL)          # 回転の時定数。k を変えるときは、これが変わらないように慣性も変える
CASES = [('変更なし', {}),
         ('慣性・遊び・ねじれを外す', dict(Ir=0.0, K_gear=0.0, gap=0.0)),
         ('遊び・ねじれを外す', dict(K_gear=0.0, gap=0.0)),
         ('遊びだけ外す', dict(gap=0.0)),
         ('摩擦の電圧を両向きとも 0.73 V に', dict(V0=0.73, V0_rev=0.73)),
         ('重心の向きのずれを 10 deg に', dict(alpha=np.radians(10))),
         ('Kt/Ra を 0.0217 に（慣性も式で変える）', dict(k=K, Ir=2 * K * KE_REAL * T_ROT - I1))]


def floorstart_lift(p):
    """助走なしで、SwingupFloorStart の 1 回目と同じ電圧をかけたときに、車体が持ち上がる角度 [deg]"""
    src = (FLOORSTART / 'trajectory.h').read_text(encoding='utf-8')
    tau, om = (np.array([float(v) for v in re.findall(r'-?\d+\.\d+', re.search(n + r'\[.*?\{(.*?)\}', src, re.S).group(1))])
               for n in ('trajTau', 'trajOmega'))
    command = RA / KT * tau / 2 + KE * om
    lines = (FLOORSTART / 'SwingupFloorStart_0001.txt').read_text(encoding='utf-8').splitlines()
    d = np.array([[float(v) for v in x.split(',')] for x in lines if x.count(',') == 5 and x[0].isdigit()])
    batt0 = next(float(x.split('=')[1]) for x in lines if 'battery_mV' in x) / 1000
    X, sigma = rest_state(p), 0
    th0, top = X[2], X[2]
    for n in range(80):                           # 0.4 s まで
        V = int(np.clip(command[n] / batt0, -1, 1) * 300) / 300 * np.interp(n * DT_CTRL, d[:, 0], d[:, 5])
        for _ in range(N_SUB):
            X, sigma = step(X, V, DT_CTRL / N_SUB, p, sigma)
        top = max(top, X[2])
    return np.degrees(top - th0)


def run(case):
    p = Params(**{**OCT_FLOOR, **case[1]})
    s, logs = simulate(p, **TRAJ['v2'], t_end=0.6), [load_log(f) for f in FLOOR]
    return peak(s), np.mean([rms_error(s, l) for l in logs]), np.mean([rms_error(s, l, 0.6) for l in logs]), floorstart_lift(p)


if __name__ == '__main__':
    with ProcessPoolExecutor() as ex:
        for (name, _), r in zip(CASES, ex.map(run, CASES)):
            print(f'{name}：最大 {r[0]:.1f} deg、角度の差 {r[1]:.1f} deg（0.3 s まで）・{r[2]:.1f} deg（0.6 s まで）、助走なしの持ち上がり {r[3]:.1f} deg')
