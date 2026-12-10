# Python port of the 8-DOF model (dx300_params, kvec, Mmat, Gvec, hvec, dyn_flex)
# plus the force post-processing of forces.m. Used to check run_06_forces.m.
# Run: python3 matlab/flex8dof/check_forces_python.py   (needs numpy, scipy)
import numpy as np
from scipy.integrate import solve_ivp

def params():
    p = dict(g=9.81, r0=0.60, z0=2.00)
    p['L'] = np.array([6.245, 3.10, 1.60]); p['lc'] = np.array([2.90, 1.30, 0.70])
    p['m'] = np.array([2330., 1050., 1120.]); p['Ic'] = p['m']*p['L']**2/12; p['I1'] = 6.0e4
    p['beta'] = 1.5e9; p['Vh'] = 0.003
    p['cyl'] = np.array([[0.140*2**.5, 0.095*2**.5, 1.440, 0.80],
                         [0.150, 0.105, 1.755, 0.70],
                         [0.140, 0.090, 1.150, 0.50]])
    k = np.zeros(4)
    for i in range(3):
        b, r, s, a = p['cyl'][i]; AA = np.pi/4*b**2; AB = AA-np.pi/4*r**2
        k[i+1] = p['beta']*(AA**2/(AA*s/2+p['Vh']) + AB**2/(AB*s/2+p['Vh']))*a**2
    p['Dm'] = 194.5e-6/(2*np.pi); p['ig'] = 1280/9.9; Vm = 0.002
    k[0] = 2*p['beta']*p['Dm']**2/Vm*p['ig']**2
    p['k'] = k; p['K'] = np.diag(k)
    p['J'] = np.diag([0.05*p['ig']**2, 2*150*0.8**2, 150*0.7**2, 100*0.5**2])
    p['B'] = np.diag([2e3, 5e3, 3e3, 1e3])
    p['thref'] = np.arctan2(-0.682, 6.208); p['Bpin'] = np.array([0.571, -0.695])
    p['Cref'] = np.array([2.629, 0.850]); p['Lclosed'] = 2.010
    p['q0'] = np.deg2rad([0, 30, -80, -60.])
    p['tau0'] = G(p['q0'], p); p['th0'] = p['q0'] + np.linalg.solve(kvec(p['q0'], p), p['tau0'])
    M0 = M(p['q0'], p)
    p['D'] = np.diag(2*0.05*np.sqrt(k*np.diag(M0)))
    p['Kp'] = 0.5*p['K']; p['Kd'] = np.diag(2*0.9*np.sqrt(np.diag(p['Kp'])*(np.diag(p['J'])+np.diag(M0))))
    p['ref'] = lambda t: np.deg2rad([10*(t >= 3), 5*(t >= 1), 0, 0])
    return p

def kin(q, p, i):
    ph = np.cumsum(q[1:4]); r = p['r0']; z = p['z0']; dr = np.zeros(3); dz = np.zeros(3); n = min(i, 3)
    for j in range(1, n+1):
        l = p['lc'][j-1] if j == i else p['L'][j-1]
        r += l*np.cos(ph[j-1]); z += l*np.sin(ph[j-1]); dr[:j] -= l*np.sin(ph[j-1]); dz[:j] += l*np.cos(ph[j-1])
    return r, z, dr, dz, ph[n-1]

def M(q, p):
    Mm = np.zeros((4, 4)); Mm[0, 0] = p['I1']
    for i in range(1, 4):
        r, _, dr, dz, ph = kin(q, p, i); Mm[0, 0] += p['m'][i-1]*r**2 + p['Ic'][i-1]*np.cos(ph)**2
        a = np.array([1.]*i + [0.]*(3-i)); Mm[1:, 1:] += p['m'][i-1]*(np.outer(dr, dr)+np.outer(dz, dz)) + p['Ic'][i-1]*np.outer(a, a)
    return Mm

def G(q, p):
    g = np.zeros(4)
    for i in range(1, 4): g[1:] += p['m'][i-1]*p['g']*kin(q, p, i)[3]
    return g

def h(q, qd, p, e=1e-6):
    Md = np.zeros((4, 4)); g2 = np.zeros(4)
    for k in range(4):
        d = np.zeros(4); d[k] = e; dM = (M(q+d, p)-M(q-d, p))/(2*e); Md += dM*qd[k]; g2[k] = qd@dM@qd
    return Md@qd - 0.5*g2

def Lcyl(t, p):
    a = t - p['thref']; R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    return np.linalg.norm(R@p['Cref'] - p['Bpin'])

def boom_arm(q2, p, e=1e-6): return (Lcyl(q2+e, p) - Lcyl(q2-e, p))/(2*e)

def kvec(q, p):
    k = p['k'].copy(); b, r, s, _ = p['cyl'][0]; AA = np.pi/4*b**2; AB = AA-np.pi/4*r**2
    x = min(max(Lcyl(q[1], p)-p['Lclosed'], 0), s)
    k[1] = p['beta']*(AA**2/(AA*x+p['Vh']) + AB**2/(AB*(s-x)+p['Vh']))*boom_arm(q[1], p)**2
    return np.diag(k)

def dyn(t, x, p):
    q, qd, th, thd = x[:4], x[4:8], x[8:12], x[12:]
    s = kvec(q, p)@(th-q) + p['D']@(thd-qd)
    tau = p['tau0'] + p['Kp']@(p['th0']+p['ref'](t)-th) - p['Kd']@thd
    qdd = np.linalg.solve(M(q, p), s - h(q, qd, p) - G(q, p))
    thdd = np.linalg.solve(p['J'], tau - p['B']@thd - s)
    return np.concatenate([qd, qdd, thd, thdd])

def forces(t, x, xd, p):
    """Joint torques, cylinder forces, chamber pressures and joint resultant forces at one instant."""
    q, qd, th, thd = x[:4], x[4:8], x[8:12], x[12:]; qdd = xd[4:8]
    s = kvec(q, p)@(th-q) + p['D']@(thd-qd)                 # torque through each joint spring [N m]
    arms = np.array([boom_arm(q[1], p), p['cyl'][1, 3], p['cyl'][2, 3]])
    F = s[1:]/arms                                           # cylinder force, + = pushing [N]
    pr = np.zeros(3)
    for i in range(3):
        b, r, _, _ = p['cyl'][i]; AA = np.pi/4*b**2; AB = AA-np.pi/4*r**2
        pr[i] = F[i]/AA if F[i] >= 0 else F[i]/AB           # head side (+) or rod side (-) [Pa], other side at 0
    dp_swing = s[0]/p['ig']/p['Dm']                          # swing motor pressure difference [Pa]
    # joint resultant forces: everything outboard of the joint, in (radial, tangential, vertical)
    w1, a1 = qd[0], qdd[0]; R = np.zeros((3, 3)); acc = []
    for i in range(1, 4):
        r, z, dr, dz, _ = kin(q, p, i)
        rd, zd = dr@qd[1:], dz@qd[1:]
        e = 1e-6; r2, z2, dr2, dz2, _ = kin(q+e*qd, p, i)        # directional derivative for Jdot*qd
        rdd = dr@qdd[1:] + ((dr2-dr)/e)@qd[1:]; zdd = dz@qdd[1:] + ((dz2-dz)/e)@qd[1:]
        acc.append(np.array([rdd - r*w1**2, r*a1 + 2*rd*w1, zdd]))
    for j in range(3):                                       # joint j: boom foot, boom-arm, arm-bucket
        for i in range(j, 3):
            R[j] += p['m'][i]*(acc[i] - np.array([0, 0, -p['g']]))
    return s, F, pr, dp_swing, R

if __name__ == '__main__':
    p = params(); x0 = np.concatenate([p['q0'], np.zeros(4), p['th0'], np.zeros(4)])
    tt = np.arange(0, 6.0001, 0.005)
    sol = solve_ivp(lambda t, x: dyn(t, x, p), [0, 6], x0, method='Radau', t_eval=tt, rtol=1e-6, atol=1e-8, max_step=0.01)
    out = []
    for n, t in enumerate(sol.t):
        x = sol.y[:, n]; out.append(forces(t, x, dyn(t, x, p), p))
    s0, F0, pr0, dp0, R0 = out[0]
    W = p['m'].sum()*p['g']
    print(f'Static check t=0: boom-foot vertical resultant {R0[0,2]/1e3:.2f} kN, expected weight {W/1e3:.2f} kN')
    print(f'  boom cyl force {F0[0]/1e3:.1f} kN, head pressure {pr0[0]/1e5:.1f} bar; arm {F0[1]/1e3:.1f} kN ({pr0[1]/1e5:.1f} bar); bucket {F0[2]/1e3:.1f} kN ({pr0[2]/1e5:.1f} bar)')
    Fs = np.array([o[1] for o in out]); Ps = np.array([o[2] for o in out]); Rs = np.array([o[4] for o in out]); dps = np.array([o[3] for o in out])
    names = ['boom', 'arm', 'bucket']
    for i in range(3):
        print(f'{names[i]:6s} cyl force {Fs[:,i].min()/1e3:7.1f} .. {Fs[:,i].max()/1e3:7.1f} kN, pressure {Ps[:,i].min()/1e5:6.1f} .. {Ps[:,i].max()/1e5:6.1f} bar (relief 330)')
    print(f'swing motor dp {dps.min()/1e5:.1f} .. {dps.max()/1e5:.1f} bar (relief 275)')
    for j, nm in enumerate(['boom foot', 'boom-arm', 'arm-bucket']):
        mag = np.linalg.norm(Rs[:, j], axis=1)
        print(f'{nm:10s} joint resultant |R| {mag.min()/1e3:6.1f} .. {mag.max()/1e3:6.1f} kN (static {mag[0]/1e3:.1f}), max tangential {np.abs(Rs[:,j,1]).max()/1e3:.2f} kN')
