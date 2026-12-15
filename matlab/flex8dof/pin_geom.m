function g = pin_geom()
% Design-A pins of the Simscape model dx300_excavator (global, design pose) and what follows from
% them: link angles of that pose (REF), pin positions in each link's own frame (LOC), rocker and
% link lengths. Boom pins A1, A2, B1, B3 = DX300; arm/bucket pins = MathWorks defaults (ESTIMATED).
% Same numbers as dx300sim/flex8dof_pins.py.
P.A1 = [0.0 0.7];  P.A2 = [0.571 0.005];  P.B1 = [1.8461 2.7558];
P.B2 = [1.80504051576855 4.12687305508009];  P.B3 = [5.7103 3.2293];
P.C1 = [5.66423534711258 4.26413744604679];  P.C2 = [6.45282899816691 3.64176675384092];
P.C3 = [7.23751289059799 1.59793868517682];  P.C4 = [7.59575593435569 0.933947442765286];
P.E1 = [8.02253937172816 2.04405382045514];  P.D1 = [8.14673051743287 1.33929256596639];
P.D2 = [8.35009873554896 -0.888539818092218];
ang = @(a,b) atan2(b(2)-a(2), b(1)-a(1));
g.REF.boom = ang(P.A1,P.B3);  g.REF.arm = ang(P.B3,P.C4);  g.REF.bucket = ang(P.C4,P.D2);
loc = @(n,o,ref) rot2(-ref, P.(n) - P.(o));
g.LOC.A2 = P.A2 - P.A1;
for n = {'B1','B2','B3'},      g.LOC.(n{1}) = loc(n{1},'A1',g.REF.boom);  end
for n = {'C1','C2','C3','C4'}, g.LOC.(n{1}) = loc(n{1},'B3',g.REF.arm);   end
g.LOC.D1 = loc('D1','C4',g.REF.bucket);
g.LOC.D2 = loc('D2','C4',g.REF.bucket);          % bucket tip (teeth)
g.LOC.E1_arm = loc('E1','B3',g.REF.arm);          % design-pose E1 on the arm, picks the branch
g.L_rocker = norm(P.E1 - P.C3);  g.L_link = norm(P.E1 - P.D1);
g.P = P;
end

function v = rot2(a, v)
v = ([cos(a) -sin(a); sin(a) cos(a)]*v(:))';
end
