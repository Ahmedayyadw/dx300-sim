function j1_clay
% Independent state integration with frozen Python load and sampled boom command.
U=readtable('rl/j1_clay_inputs.csv');
p=dx300_params();
cfg=jsondecode(fileread('configs/j1_checks.yaml'));
p.L(3)=cfg.bucket_m; p=with_payload(p,0);
m=diag(Mmat(p.q0,p));
p.D=diag(2*0.05*sqrt(diag(p.K).*m));
p.Kd=diag(2*0.9*sqrt(diag(p.Kp).*(diag(p.J)+m)));
p.relief=330*0.980665e5; p.relief_swing=cfg.swing_bar(1)*1e5; p.sat=true;
p.boom_losses=true; p.Fc=1900; p.cv=2500; p.v_eps=1e-3;
p.Q=494/60e3; p.c_flow=1e8;
wps=struct('name',{'start','dig','lift_swing','dump','swing_back'},...
 'q_deg',{[0 -5 -60 0],[0 -5 -105 -70],[90 50 -100 -70],[90 50 -70 0],[0 -5 -60 0]},...
 'payload',{0,0,2286,2286,0});
ref=cycle_ref(wps,[.4 .3 .25 .5],[.28 .5 .6 1],.2);
q=cycle_eval(ref,0);
x=[q;zeros(4,1);q+kvec(q,p)\Gvec(q,p);zeros(4,1)];
opts=odeset('RelTol',1e-6,'AbsTol',1e-8);
out=zeros(height(U),15);
dt=U.t(2)-U.t(1);
for k=1:height(U)
    p=with_payload(p,U.payload(k));
    ext=[0;U.boom_ext(k);U.arm_ext(k);U.bucket_ext(k)];
    dig=U.dig(k); ub=U.boom(k);
    p.tau_fn=@(t,y,pp) command(t,y,pp,ref,dig,ub);
    [ts,X]=ode15s(@(t,y) loaded(t,y,p,ext),U.t(k)+(0:min(cfg.fine_s):dt),x,opts);
    power=zeros(numel(ts),4);
    for i=1:numel(ts)
        y=X(i,:)';
        [lo,hi]=relief_limits(y(1:4),p);
        tau=min(max(p.tau_fn(ts(i),y,p),lo),hi);
        tau(2)=tau(2)-boom_losses(y(1:4),y(14),p);
        power(i,:)=(tau.*y(13:16))'/1000;
    end
    x=X(end,:)';
    f=forces(ts(end),x,p);
    out(k,:)=[ts(end) x(1:8)' [f.p f.dps]/1e5 trapz(ts,sum(max(power,0),2)) trapz(ts,sum(max(-power,0),2))];
end
writetable(array2table(out,'VariableNames',{'t','swing','boom','arm','bucket','ws','wb','wa','wk',...
 'pBoom','pArm','pBucket','pSwing','drive_kJ','negative_kJ'}),'rl/j1_clay_matlab.csv');
end

function tau=command(t,y,p,ref,dig,ub)
tau=cycle_tau(t,y,p,ref,ub);
if dig
    [r,v]=cycle_eval(ref,t);
    G=Gvec(r,p);
    all=G+p.Kp*(r+kvec(r,p)\G-y(9:12))+p.Kd*(v-y(13:16));
    tau(2)=all(2);
end
end

function dx=loaded(t,y,p,ext)
dx=dyn_flex(t,y,p);
dx(5:8)=dx(5:8)+Mmat(y(1:4),p)\ext;
end
