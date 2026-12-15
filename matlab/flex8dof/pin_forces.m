function f = pin_forces(t, x, p, g)
% In-plane (r, z) force vectors [N] at every pin, on the part named first (Lesson 11):
%   A chassis->boom, B3 boom->arm, C4 arm->bucket (main pins); boom_cyl, arm_cyl, bkt_cyl
%   (cylinder on its rod-end part, + = pushing); rocker_C3 (on arm), link_D1 (on bucket).
% Newton per link, outer to inner: m_i (a_i - g) = sum of the forces on link i;
% node E1 (bucket cylinder rod + rocker + link, massless) in equilibrium.
% Same as dx300sim/flex8dof_pins.py pin_forces.
q = x(1:4);
fr = forces(t, x, p);
pos = pin_positions(q, g);
gv = [0 -p.g];
ma = zeros(3,2);
for i = 1:3, ma(i,:) = p.m(i)*(fr.acc(i,[1 3]) - gv); end
Fc = fr.F;
u = @(a,b) (b - a)/norm(b - a);
F_B1 = Fc(1)*u(pos.A2, pos.B1);
u_a = u(pos.B2, pos.C1);  F_C1 = Fc(2)*u_a;  F_B2 = -F_C1;
u_k = u(pos.C2, pos.E1);  u_r = u(pos.C3, pos.E1);  u_l = u(pos.D1, pos.E1);
fl = [u_r(:) u_l(:)] \ (-Fc(3)*u_k(:));
F_D1 = -fl(2)*u_l;  F_C3 = -fl(1)*u_r;  F_C2 = -Fc(3)*u_k;
R_C4 = ma(3,:) - F_D1;
R_B3 = ma(2,:) + R_C4 - F_C1 - F_C2 - F_C3;
R_A  = ma(1,:) + R_B3 - F_B1 - F_B2;
f.A = R_A;  f.B3 = R_B3;  f.C4 = R_C4;
f.boom_cyl = F_B1;  f.arm_cyl = F_C1;  f.bkt_cyl = Fc(3)*u_k;
f.rocker_C3 = F_C3;  f.link_D1 = F_D1;
f.acc = fr.acc(:,[1 3]);                 % COM accelerations in the plane (r, z)
f.resultant = fr.R(:,[1 3]);  f.F = Fc;  f.p = fr.p;  f.dps = fr.dps;
end
