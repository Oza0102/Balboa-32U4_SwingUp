"""実測パラメータのモデルで、寝た状態（-27°）から起き上がる電圧軌道 V(t) を作る（CasADi・直接法）。"""
import numpy as np, casadi as ca, os, sys

P = dict(m2=0.288, s=0.0175/np.cos(np.radians(10)), I2=2.3e-4, r=0.04, m1=0.04, I1=4.5e-5, g=9.81,
         k=0.0217, Ke=0.351, V0=0.73, alpha=np.radians(10.0),
         th0=np.radians(-27.0), Vmax=6.5, mu=0.7)

def dyn(X, V, p=P):
    x, q, dx, dq = X[0], X[1], X[2], X[3]
    qa = q + p['alpha']; s = p['s']; m2 = p['m2']; r = p['r']
    w = dx/r + dq
    tau = 2*p['k']*(V - p['Ke']*w - p['V0']*ca.tanh(w/0.5))
    Mt = p['m1'] + m2 + p['I1']/r**2; J = p['I2'] + m2*s**2; c = -m2*s*ca.sin(qa)
    b1 = m2*s*ca.cos(qa)*dq**2 + tau/r; b2 = -m2*p['g']*s*ca.cos(qa) + tau
    det = Mt*J - c*c
    ddx = (J*b1 - c*b2)/det; ddq = (Mt*b2 - c*b1)/det
    return ca.vertcat(dx, dq, ddx, ddq)

def ground(X, A, p=P):
    q, dq = X[1], X[3]; ddx, ddq = A[2], A[3]; qa = q + p['alpha']; s=p['s']; m2=p['m2']
    F = (p['m1']+m2)*ddx - m2*s*(ca.sin(qa)*ddq + ca.cos(qa)*dq**2)
    N = (p['m1']+m2)*p['g'] + m2*s*(ca.cos(qa)*ddq - ca.sin(qa)*dq**2)
    return F, N

def solve(tf, N=200, p=P, verbose=False, v0=0.0):
    opti = ca.Opti(); dt = tf/N
    X = opti.variable(4, N+1); U = opti.variable(1, N)
    def rk4(x, u):
        k1 = dyn(x, u, p); k2 = dyn(x+dt/2*k1, u, p); k3 = dyn(x+dt/2*k2, u, p); k4 = dyn(x+dt*k3, u, p)
        return x + dt/6*(k1+2*k2+2*k3+k4)
    J = 0
    for i in range(N):
        opti.subject_to(X[:, i+1] == rk4(X[:, i], U[0, i]))
        A = dyn(X[:, i], U[0, i], p); F, Nn = ground(X[:, i], A, p)
        opti.subject_to(Nn >= 0.2*(p['m1']+p['m2'])*p['g'])
        opti.subject_to(opti.bounded(-p['mu']*Nn, F, p['mu']*Nn))
        J += U[0, i]**2*dt
        if i > 0: J += 1e-3*(U[0, i]-U[0, i-1])**2/dt
    opti.subject_to(opti.bounded(-p['Vmax'], U, p['Vmax']))
    opti.subject_to(X[1, :] >= p['th0'])
    opti.subject_to(X[1, :] <= np.radians(150))
    opti.subject_to(X[:, 0] == ca.vertcat(0, p['th0'], v0, 0))
    opti.subject_to(X[1, N] == np.pi/2 - p['alpha'])
    opti.subject_to(X[3, N] == 0); opti.subject_to(X[2, N] == 0)
    opti.minimize(J)
    # 初期値：θ を直線で
    opti.set_initial(X[1, :], np.linspace(p['th0'], np.pi/2-p['alpha'], N+1))
    opti.set_initial(U, 3.0)
    opti.solver('ipopt', {'print_time': False}, {'print_level': 5 if verbose else 0, 'sb': 'yes', 'max_iter': 3000})
    try:
        sol = opti.solve()
        return True, sol.value(X), sol.value(U), dt
    except RuntimeError:
        # 「解なし」は解が存在しないとは限らない。IPOPT がなぜ止まったかを表示する
        st = opti.stats()
        print('  IPOPT の終了理由:', st.get('return_status'), ' 反復回数:', st.get('iter_count'))
        return False, opti.debug.value(X), opti.debug.value(U), dt

if __name__ == '__main__':
    print('CasADi', ca.__version__)
    # 実機で使った軌道：助走 -0.55 m/s から、tf = 1.0 s、200 区間（5 ms）
    # --verbose を付けると IPOPT の途中経過をすべて表示する
    ok, Xs, Us, dt = solve(1.0, N=200, v0=-0.55, verbose='--verbose' in sys.argv)
    print('解あり' if ok else '解なし', ' 最大電圧 %.2f V  最大角 %.1f°  終端角 %.1f°' % (
        np.abs(Us).max(), np.degrees(Xs[1]).max(), np.degrees(Xs[1, -1])))
    t = np.arange(len(Us)) * dt
    folder = os.path.dirname(os.path.abspath(__file__))
    np.savetxt(os.path.join(folder, 'swingup_v2.csv'), np.column_stack([t, Xs[0, :-1], Xs[1, :-1], Xs[2, :-1], Xs[3, :-1], Us]),
               delimiter=',', header='t,x,theta,dx,dtheta,V', comments='', fmt='%.6f')
    # 助走なし（v0 = 0）では解が見つからないことの確認
    if '--scan' in sys.argv:
        for tf in [0.75, 1.0, 1.5, 2.0, 3.0]:
            ok0, X0, U0, _ = solve(tf, N=150)
            print('助走なし tf=%.2f: %s' % (tf, '解あり' if ok0 else '解なし'))
