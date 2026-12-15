"""Lab L23 (first pass): fit the placeholder geometry (boom-foot radius r0, height z0, bucket length,
arm angle limits) to the official DX300LCA working range (Dx300.pdf, SP002026 p.12, 3.1 m arm, 1.27 m3 bucket).
Fit targets: A max reach, B reach at ground, C max depth, F max digging height, G max bucket-pin height.
Independent checks (not fitted): L min reach at ground, K min radius at 8 ft depth, D loading height.
First result (15 Dec 2026): targets within 0.5 %, but the independent checks fail (bucket range and arm
crowd limit are still placeholders) -> NOT applied to the model; waiting for the dealer closed lengths."""
import sys,math,numpy as np; sys.path.insert(0,'.')
from scipy.optimize import minimize
from dx300sim import flex8dof as F
p=F.params(); L01=p['L'][:2]
OFF=dict(A=10.745,B=10.550,C=7.380,F=10.310,G=8.855)
b=(-47.1,59.3); k=(-76.8,54.2)
def env(x,n=25):
    r0,z0,L3,amin,amax=x
    Q2=np.radians(np.linspace(*b,n));Q3=np.radians(np.linspace(amin,amax,n));Q4=np.radians(np.linspace(*k,n))
    q2,q3,q4=np.meshgrid(Q2,Q3,Q4,indexing='ij')
    px=r0+L01[0]*np.cos(q2)+L01[1]*np.cos(q2+q3); pz=z0+L01[0]*np.sin(q2)+L01[1]*np.sin(q2+q3)
    tx=px+L3*np.cos(q2+q3+q4); tz=pz+L3*np.sin(q2+q3+q4)
    m=np.abs(tz)<0.08
    return dict(A=tx.max(),B=tx[m].max() if m.any() else 0,C=-tz.min(),F=tz.max(),G=pz.max())
def cost(x):
    e=env(x); return sum(((e[k]-OFF[k])/OFF[k])**2 for k in OFF)
x0=[0.6,2.0,1.6,-150,-33]
r=minimize(cost,x0,method='Nelder-Mead',options=dict(maxiter=600,xatol=1e-3,fatol=1e-9))
x=r.x; e=env(x,n=61)
print('fit r0 %.3f z0 %.3f L_bucket %.3f arm %.1f..%.1f deg'%tuple(x))
for kk in OFF: print(kk,'official %.3f model %.3f err %+.2f%%'%(OFF[kk],e[kk],(e[kk]-OFF[kk])/OFF[kk]*100))
# independent checks (not used in the fit)
r0,z0,L3,amin,amax=x; n=61
Q2=np.radians(np.linspace(*b,n));Q3=np.radians(np.linspace(amin,amax,n));Q4=np.radians(np.linspace(*k,n))
q2,q3,q4=np.meshgrid(Q2,Q3,Q4,indexing='ij')
px=r0+L01[0]*np.cos(q2)+L01[1]*np.cos(q2+q3); pz=z0+L01[0]*np.sin(q2)+L01[1]*np.sin(q2+q3)
ph=q2+q3+q4; tx=px+L3*np.cos(ph); tz=pz+L3*np.sin(ph)
m=np.abs(tz)<0.08; print('L min digging reach at ground: official 0.625 model %.3f'%tx[m].min())
m=np.abs(tz+2.438)<0.08; print('K min radius at 8 ft depth: official 2.990 model %.3f'%tx[m].min())
dn=np.abs(np.degrees(ph)+90)<4; print('D loading height (teeth straight down): official 7.240 model %.3f'%tz[dn].max())
print('Lab21 dig_start tip', F.tip(np.radians([0,-5,-60,0]),dict(p,r0=r0,z0=z0,L=np.array([*L01,L3]))))
