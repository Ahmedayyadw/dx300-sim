# Python port of dx300_params.m / Mmat.m / Gvec.m / run_04_modes.m.
# Prints natural frequencies with the OLD placeholder set and the NEW official set.
# Run: python3 matlab/flex8dof/check_modes_python.py  (needs numpy, scipy)
import numpy as np
def params(new):
    p={}
    p['g']=9.81; p['r0']=0.6; p['z0']=2.0
    if new:
        L=[6.245,3.10,1.60]; m=[2330,1050,1120]
        cyl=[[0.140*2**.5,0.095*2**.5,1.440,0.80],[0.150,0.105,1.755,0.70],[0.140,0.090,1.150,0.50]]
        Dm=194.5e-6/(2*np.pi); ig=1280/9.9
    else:
        L=[6.25,3.10,1.60]; m=[2330,1200,1100]
        cyl=[[0.140*2**.5,0.095*2**.5,1.45,0.80],[0.150,0.105,1.60,0.70],[0.135,0.095,1.10,0.50]]
        Dm=150e-6/(2*np.pi); ig=150
    p['L']=np.array(L); p['lc']=np.array([2.9,1.3,0.7]); p['m']=np.array(m,float)
    p['Ic']=p['m']*p['L']**2/12; p['I1']=6e4
    beta=1.5e9; Vh=0.003; k=np.zeros(4)
    for i,(b,r,s,a) in enumerate(cyl):
        AA=np.pi/4*b**2; AB=AA-np.pi/4*r**2; VA=AA*s/2+Vh; VB=AB*s/2+Vh
        k[i+1]=beta*(AA**2/VA+AB**2/VB)*a**2
    Vm=0.002; k[0]=2*beta*Dm**2/Vm*ig**2; p['K']=np.diag(k); return p
def kin(q,p,i):
    ph=np.cumsum(q[1:4]); r=p['r0']; z=p['z0']; dr=np.zeros(3); dz=np.zeros(3); n=min(i,3)
    for j in range(1,n+1):
        l=p['lc'][j-1] if j==i else p['L'][j-1]
        r+=l*np.cos(ph[j-1]); z+=l*np.sin(ph[j-1])
        dr[:j]-=l*np.sin(ph[j-1]); dz[:j]+=l*np.cos(ph[j-1])
    return r,z,dr,dz,ph[n-1]
def M(q,p):
    Mm=np.zeros((4,4)); Mm[0,0]=p['I1']
    for i in range(1,4):
        r,_,dr,dz,ph=kin(q,p,i); Mm[0,0]+=p['m'][i-1]*r**2+p['Ic'][i-1]*np.cos(ph)**2
        a=np.array([1]*i+[0]*(3-i),float)
        Mm[1:,1:]+=p['m'][i-1]*(np.outer(dr,dr)+np.outer(dz,dz))+p['Ic'][i-1]*np.outer(a,a)
    return Mm
def G(q,p):
    g=np.zeros(4)
    for i in range(1,4):
        _,_,_,dz,_=kin(q,p,i); g[1:]+=p['m'][i-1]*p['g']*dz
    return g
import scipy.linalg as sl
for new in (False,True):
    p=params(new); print('NEW' if new else 'OLD','k =',np.round(np.diag(p['K']),-3))
    for b in (-10,30,60):
        q=np.deg2rad([0,b,-80,-60]); e=1e-6; dG=np.zeros((4,4))
        for j in range(4):
            d=np.zeros(4); d[j]=e; dG[:,j]=(G(q+d,p)-G(q-d,p))/(2*e)
        w=np.sort(np.sqrt(np.abs(sl.eigvals(p['K']+dG,M(q,p)).real)))/(2*np.pi)
        print(f'  boom {b:4d} deg: modes Hz', np.round(w,2))
