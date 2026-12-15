function f = forces(t,x,p)
% Forces at one instant of the 8-DOF model, x = [q; qd; th; thd].
%   f.s   joint spring torques [N m] (swing, boom, arm, bucket)
%   f.F   cylinder forces [N] (boom pair, arm, bucket), + = pushing
%   f.p   chamber pressure [Pa]: + head side, - rod side (other side assumed at 0)
%   f.dps swing motor pressure difference [Pa]
%   f.R   3x3 joint resultant forces [N] (rows: boom foot, boom-arm, arm-bucket;
%         columns: radial, tangential, vertical) = everything outboard of the
%         joint (pin + cylinder load together; splitting needs the arm/bucket pins)
q = x(1:4); qd = x(5:8); th = x(9:12); thd = x(13:16);
xd = dyn_flex(t,x,p);  qdd = xd(5:8);
f.s = kvec(q,p)*(th-q) + p.D*(thd-qd);
e = 1e-6;
arms = cyl_arms(q, p);   % boom from its pins; arm/bucket from their pins (step 5) or (PH)
f.F = f.s(2:4)' ./ arms;
f.p = zeros(1,3);
for i = 1:3
    AA = pi/4*p.cyl(i,1)^2;  AB = AA - pi/4*p.cyl(i,2)^2;
    if f.F(i) >= 0, f.p(i) = f.F(i)/AA; else, f.p(i) = f.F(i)/AB; end
end
f.dps = f.s(1)/p.ig/p.Dm;
w1 = qd(1); a1 = qdd(1); acc = zeros(3,3);
for i = 1:3
    [r,~,dr,dz] = kin(q,p,i);  [~,~,dr2,dz2] = kin(q+e*qd,p,i);
    rd = dr*qd(2:4);
    rdd = dr*qdd(2:4) + ((dr2-dr)/e)*qd(2:4);
    zdd = dz*qdd(2:4) + ((dz2-dz)/e)*qd(2:4);
    acc(i,:) = [rdd - r*w1^2, r*a1 + 2*rd*w1, zdd];
end
f.acc = acc;                 % COM accelerations (radial, tangential, vertical), for pin_forces.m
f.R = zeros(3,3);
for j = 1:3
    for i = j:3
        f.R(j,:) = f.R(j,:) + p.m(i)*(acc(i,:) - [0 0 -p.g]);
    end
end
end

function L = boomcyl(t,p)
a = t - p.pins.thref;  R = [cos(a) -sin(a); sin(a) cos(a)];
L = norm(R*p.pins.Cref(:) - p.pins.B(:));
end
