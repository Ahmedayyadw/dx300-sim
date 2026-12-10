function [L, a] = arm_cyl(q3, p)
% Arm cylinder length L [m] and moment arm a = dL/dq3 [m] (step 5, full geometry).
% Pins B2 (boom), C1 (arm) rotate about B3; only the arm-to-boom angle q3 matters.
% Same as dx300sim/flex8dof.py arm_cyl (exact, no lookup table).
g = p.pins_ab; e = 1e-6;
f = @(d) norm(g.B3 + rot(d, g.C1 - g.B3) - g.B2);
d = q3 - g.q3_ref;  L = f(d);  a = (f(d+e) - f(d-e))/(2*e);
end
function v = rot(a, v)
v = [cos(a) -sin(a); sin(a) cos(a)]*v(:);  v = v';
end
