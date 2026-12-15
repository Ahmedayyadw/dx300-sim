function L = link_loads(q, f, p, g)
% Every force on each link of the front (free-body diagrams, Lessons 6-7, 11), from pin_forces.m.
% L(k).name, L(k).outline (polygon of the link's pins, r-z relative to A1) and L(k).F: struct array
% with fields name, at (point), v (force vector [N]), dashed (true = inertia, d'Alembert -m*a).
% Check: for every link the vectors add up to zero (sum of forces + weight - m*a = 0).
P = pin_positions(q, g);
ph = cumsum(q(2:4));
com = @(origin, i) origin + p.lc(i)*[cos(ph(i)) sin(ph(i))];
W = @(i) [0, -p.m(i)*p.g];
c = {com(P.A, 1), com(P.B3, 2), com(P.C4, 3)};
F = @(n, at, v, d) struct('name', n, 'at', at, 'v', v, 'dashed', d);
L(1).name = 'Boom';  L(1).outline = [P.A; P.B1; P.B3; P.B2; P.A];
L(1).F = [F('A1 pin', P.A, f.A, false), F('boom cyl', P.B1, f.boom_cyl, false), ...
          F('arm cyl base', P.B2, -f.arm_cyl, false), F('B3 (arm)', P.B3, -f.B3, false), ...
          F('weight', c{1}, W(1), false), F('inertia', c{1}, -p.m(1)*f.acc(1,:), true)];
L(2).name = 'Arm';  L(2).outline = [P.B3; P.C1; P.C2; P.C4; P.C3; P.B3];
L(2).F = [F('B3 pin', P.B3, f.B3, false), F('arm cyl', P.C1, f.arm_cyl, false), ...
          F('bucket cyl base', P.C2, -f.bkt_cyl, false), F('rocker', P.C3, f.rocker_C3, false), ...
          F('C4 (bucket)', P.C4, -f.C4, false), F('weight', c{2}, W(2), false), ...
          F('inertia', c{2}, -p.m(2)*f.acc(2,:), true)];
L(3).name = 'Bucket';  L(3).outline = [P.C4; P.D1; P.D2; P.C4];
L(3).F = [F('C4 pin', P.C4, f.C4, false), F('link', P.D1, f.link_D1, false), ...
          F('weight', c{3}, W(3), false), F('inertia', c{3}, -p.m(3)*f.acc(3,:), true)];
for k = 1:3
    L(k).residual = norm(sum(reshape([L(k).F.v], 2, []), 2));   % should be ~0
end
end
