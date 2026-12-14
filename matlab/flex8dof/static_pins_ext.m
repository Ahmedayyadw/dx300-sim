function f = static_pins_ext(q, p, g, F_ext, at)
% Static pin forces with an outside force F_ext [N] (r, z) acting on the bucket at point `at`
% ('D2' = bucket tip, default; 'C4' = bucket pin, for lifting). Equilibrium (Lesson 7):
%   actuator torques  tau = G(q) - J' * F_ext     (J = d(point)/d(q2..q4), virtual work)
%   cylinder forces   Fc = tau(2:4) ./ moment arms
%   pins: Newton per link with a = 0, the outside force added to the bucket.
% Returns the pin_forces.m fields + f.tau, f.Fc, f.p (pressure, + head / - rod), f.J.
if nargin < 5, at = 'D2'; end
J = point_jac(q, g, at);
tau = Gvec(q, p);  tau(2:4) = tau(2:4) - J'*F_ext(:);
arms = cyl_arms(q, p);  Fc = tau(2:4)'./arms;
pr = zeros(1,3);
for i = 1:3
    AA = pi/4*p.cyl(i,1)^2;  AB = AA - pi/4*p.cyl(i,2)^2;
    if Fc(i) >= 0, pr(i) = Fc(i)/AA; else, pr(i) = Fc(i)/AB; end
end
P = pin_positions(q, g);  gv = [0 -p.g];
ma = -p.m(:)*gv;                                     % m (0 - g) per link
u = @(a,b) (b - a)/norm(b - a);
F_B1 = Fc(1)*u(P.A2, P.B1);
F_C1 = Fc(2)*u(P.B2, P.C1);  F_B2 = -F_C1;
u_k = u(P.C2, P.E1);  u_r = u(P.C3, P.E1);  u_l = u(P.D1, P.E1);
fl = [u_r(:) u_l(:)] \ (-Fc(3)*u_k(:));
F_D1 = -fl(2)*u_l;  F_C3 = -fl(1)*u_r;  F_C2 = -Fc(3)*u_k;
R_C4 = ma(3,:) - F_D1 - F_ext(:)';
R_B3 = ma(2,:) + R_C4 - F_C1 - F_C2 - F_C3;
R_A  = ma(1,:) + R_B3 - F_B1 - F_B2;
f.A = R_A;  f.B3 = R_B3;  f.C4 = R_C4;  f.boom_cyl = F_B1;  f.arm_cyl = F_C1;  f.bkt_cyl = Fc(3)*u_k;
f.rocker_C3 = F_C3;  f.link_D1 = F_D1;  f.tau = tau;  f.Fc = Fc;  f.p = pr;  f.J = J;
end
