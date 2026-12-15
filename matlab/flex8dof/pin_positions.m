function pos = pin_positions(q, g)
% Pin positions in the vertical plane (r forward, z up), boom foot A1 at the origin, for link
% angles q (Lesson 3: point = pin + R(phi) * local). E1 = crossing of the rocker and link circles.
ph1 = q(2); ph2 = ph1 + q(3); ph3 = ph2 + q(4);
pos.A = [0 0];  pos.A2 = g.LOC.A2;
for n = {'B1','B2','B3'},      pos.(n{1}) = rot2(ph1, g.LOC.(n{1}));               end
for n = {'C1','C2','C3','C4'}, pos.(n{1}) = pos.B3 + rot2(ph2, g.LOC.(n{1}));      end
pos.D1 = pos.C4 + rot2(ph3, g.LOC.D1);
pos.D2 = pos.C4 + rot2(ph3, g.LOC.D2);
v = pos.D1 - pos.C3;  dd = norm(v);
a = (g.L_rocker^2 - g.L_link^2 + dd^2)/(2*dd);  h = sqrt(max(g.L_rocker^2 - a^2, 0));
m = pos.C3 + a*v/dd;  n = [-v(2) v(1)]/dd;
e_ref = pos.B3 + rot2(ph2, g.LOC.E1_arm);
c1 = m + h*n;  c2 = m - h*n;
if norm(c1 - e_ref) <= norm(c2 - e_ref), pos.E1 = c1; else, pos.E1 = c2; end
end

function v = rot2(a, v)
v = ([cos(a) -sin(a); sin(a) cos(a)]*v(:))';
end
