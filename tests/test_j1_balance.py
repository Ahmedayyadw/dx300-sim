import numpy as np
import pytest

from dx300sim import flex8dof as F
from dx300sim.j1_hydraulics import dispatch


def test_supply_sharing():
    flow=np.array([[247,247,0,0],[100,100,100,300],[0,0,0,0.]])
    p=np.array([[300,300,0,0],[50,50,50,50],[0,0,0,0.]])
    q,power=dispatch(flow,p,100,494,.85)
    assert power[0]==pytest.approx(100)
    assert q[1].sum()==pytest.approx(494)
    assert q[0,0]==pytest.approx(85)
    assert power[-1]==0


def test_potential_gradient():
    p=F.params()
    q=np.deg2rad([0,10,-90,-60])
    theta=q+np.linalg.solve(F.kvec(q,p),.9*F.relief_limits(q,p)[1])
    grad=F.stiffness_gradient(q,theta,p)
    def U(x):
        return .5*(theta-x)@F.kvec(x,p)@(theta-x)
    expected=np.array([(U(q+h)-U(q-h))/2e-6 for h in np.eye(4)*1e-6])
    np.testing.assert_allclose(grad-F.kvec(q,p)@(theta-q),expected,atol=.01)
    assert grad[1]==pytest.approx(-3037.72,abs=.02)
    x=np.r_[q,np.zeros(4),theta,np.zeros(4)]
    from dx300sim import flex8dof_dyn as D
    diff=F.dyn(0,x,dict(p,elastic_gradient=True))-F.dyn(0,x,p)
    np.testing.assert_allclose(D.M(q,p['P'])@diff[4:8],-grad,atol=1e-6)
    np.testing.assert_allclose(diff[12:],0)


def test_flow_singularity():
    p=F.params()
    p['Cref']=np.zeros(2)
    with pytest.raises(ValueError):
        F.boom_losses(p['q0'],1,p)


def test_pooled_power_no_credit():
    from dx300sim.j1_hydraulics import regulated_drive
    u=regulated_drive(np.array([1e5,1e5,-1e5,0]),np.ones(4),100,.8)
    np.testing.assert_allclose(u,[40000,40000,-100000,0])
