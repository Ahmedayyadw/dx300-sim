function a = boom_arm(q2,p)
% Boom cylinder moment arm dL/dq2 [m] from the boom pins (same geometry as kvec.m).
e = 1e-6;  a = (len(q2+e,p) - len(q2-e,p))/(2*e);
end
function L = len(t,p)
c = t - p.pins.thref;  R = [cos(c) -sin(c); sin(c) cos(c)];
L = norm(R*p.pins.Cref(:) - p.pins.B(:));
end
