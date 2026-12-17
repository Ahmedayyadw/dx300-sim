function [L, a] = bucket_cyl(q4, p)
% Bucket cylinder length L [m] and effective moment arm a = dL/dq4 [m] through the four-bar
% linkage (rocker C3-E1, link E1-D1, bucket pivot C4). Same as dx300sim/flex8dof.py bucket_cyl.
g = p.pins_ab; e = 1e-6;
l1 = norm(g.E1 - g.C3);  l2 = norm(g.E1 - g.D1);
d = q4 - g.q4_ref;  L = len(d);  a = (len(d+e) - len(d-e))/(2*e);
    function Lc = len(dd)
        D = g.C4 + rot(dd, g.D1 - g.C4);  v = D - g.C3;  n0 = norm(v);
        assert(n0 > abs(l1-l2) && n0 < l1+l2, "Bucket closure singular or infeasible")
    aa = (l1^2 - l2^2 + n0^2)/(2*n0);  h = sqrt(max(l1^2 - aa^2, 0));
        m = g.C3 + aa*v/n0;  n = [-v(2) v(1)]/n0;
        E1 = m + h*n;  E2 = m - h*n;
        if norm(E1 - g.E1) <= norm(E2 - g.E1), E = E1; else, E = E2; end
        Lc = norm(E - g.C2);
    end
end
function v = rot(a, v)
v = [cos(a) -sin(a); sin(a) cos(a)]*v(:);  v = v';
end
