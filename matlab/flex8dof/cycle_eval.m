function [q, qd, k] = cycle_eval(ref, t)
% Reference angles q [rad], rates qd [rad/s] and segment index k at time t (see cycle_ref.m).
k = numel(ref.seg);
for i = 1:numel(ref.seg), if t < ref.seg(i).t_end - 1e-12, k = i; break; end, end
s = ref.seg(k);  tau = t - s.t_start;
q = ref.wp{s.index};  qd = zeros(4,1);
for j = 1:4
    [r, w] = trap(tau, s.d(j), ref.vmax(j), ref.amax(j), s.T);
    q(j) = q(j) + r;  qd(j) = w;
end
end

function [r, w] = trap(t, d, vmax, amax, T)
% Rest-to-rest trapezoid over signed distance d stretched to last T (as flex8dof_cycle._trap).
a = abs(d);
if a < 1e-15 || T <= 0, r = 0; w = 0; return; end
v = min(vmax, 0.5*amax*(T - sqrt(max(T^2 - 4*a/amax, 0))));
ta = v/amax;  tc = T - 2*ta;
if t <= 0, r = 0; w = 0;
elseif t < ta, r = 0.5*amax*t^2; w = amax*t;
elseif t < ta + tc, r = 0.5*amax*ta^2 + v*(t - ta); w = v;
elseif t < T, u = T - t; r = a - 0.5*amax*u^2; w = amax*u;
else, r = a; w = 0;
end
r = sign(d)*r;  w = sign(d)*w;
end
