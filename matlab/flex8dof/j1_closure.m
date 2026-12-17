function j1_closure
% Independent global pin distances and differentiated linkage constraints.
R=readtable('rl/j1_clay_matlab.csv');
p=dx300_params();
cfg=jsondecode(fileread('configs/j1_checks.yaml'));
p.L(3)=cfg.bucket_m;
g=j1_linkage(p);
old=pin_geom();
for name={'B3','C4','D2'}
    k=name{1}; old.LOC.(k)=g.LOC.(k);
end
Q=[R.swing R.boom R.arm R.bucket];
V=[R.ws R.wb R.wa R.wk];
N=height(R);
out=zeros(N,12);
turn=@(x) [-x(2) x(1)];
for i=1:N
    u=pin_positions(Q(i,:),g);
    w=cumsum(V(i,2:4));
    vb=w(1)*turn(u.B3);
    vc=vb+w(2)*turn(u.C4-u.B3);
    v1=w(1)*turn(u.B1);
    v2=vb+w(2)*turn(u.C1-u.B3)-w(1)*turn(u.B2);
    vd=vc+w(3)*turn(u.D1-u.C4);
    c=vb+w(2)*turn(u.C3-u.B3);
    J=[u.E1-u.C3;u.E1-u.D1];
    assert(rcond(J)>eps && abs(norm(J(1,:))-g.L_rocker)<1e-9 && abs(norm(J(2,:))-g.L_link)<1e-9)
    ve=J\[dot(J(1,:),c);dot(J(2,:),vd)];
    v3=ve'-vb-w(2)*turn(u.C2-u.B3);
    d=[u.B1-u.A2;u.C1-u.B2;u.E1-u.C2];
    L=vecnorm(d,2,2);
    vel=sum(d.*[v1;v2;v3],2)./L;
    s=pin_positions(Q(i,:),old);
    before=vecnorm([s.B1-s.A2;s.C1-s.B2;s.E1-s.C2],2,2);
    r=p.r0+u.D2(1);
    out(i,:)=[L' vel' before' r*cos(Q(i,1)) r*sin(Q(i,1)) p.z0+u.D2(2)];
end
assert(all(isfinite(out),'all'))
writetable(array2table([R.t,out],'VariableNames',{'t','L1','L2','L3','v1','v2','v3','old1','old2','old3','x','y','z'}),'runs/j1_closure.csv');
end
