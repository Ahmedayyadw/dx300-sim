function [S,zero] = j1_mounts(path)
% ESTIMATED J1 assembly. Numeric frame check without loading a Simscape model.
T = readtable(path,'TextType','string');
names = ["A1","A2","B1","B2","B3","C1","C2","C3","C4","D1","D2","E1"];
assert(isequal(sort(T.node),names') && all(isfinite(T{:,2:3}),'all'))
for i=1:height(T)
    S.(T.node(i)) = T{i,2:3};
end
p = dx300_params();
g = p.pins_ab;
angle = @(u) atan2(u(2),u(1));
b = angle(S.B3-S.A1);
a = angle(S.C4-S.B3);
k = angle(S.D2-S.C4);
assert(norm(S.A1-[p.r0,p.z0])<1e-9)
assert(norm([norm(S.B3-S.A1),norm(S.C4-S.B3)]-p.L(1:2))<1e-9)
assert(norm([a-b-g.q3_ref,k-a-g.q4_ref])<1e-9)
zero = [norm(S.B1-S.A2),norm(S.C1-S.B2),norm(S.E1-S.C2)];
d = b-p.pins.thref;
B1 = [cos(d),-sin(d);sin(d),cos(d)]*p.pins.Cref(:);
expected = [norm(B1-p.pins.B(:)),arm_cyl(a-b,p),bucket_cyl(k-a,p)];
fprintf('Assembly max length difference %.9g m\n',max(abs(zero-expected)))
assert(max(abs(zero-expected))<1e-9)
end
