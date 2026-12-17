function j1_inverse_check(folder)
% Check academic lengths independently and J1 viewer and CAD references separately.
cfg=jsondecode(fileread('configs/j1_inverse.json'));
c=cfg.academic;
r=readtable(fullfile(folder,'j1_inverse.csv'),'TextType','string','VariableNamingRule','preserve');
p=dx300_params();
p.L(3)=jsondecode(fileread('configs/j1_checks.yaml')).bucket_m;
rot=@(q,v) [cos(q) -sin(q);sin(q) cos(q)]*v(:);
for j=1:height(r)
    q=deg2rad(r{j,6:8});
    if r{j,1}=="LC5"
        B=rot(q(1),c.boom_rod)+c.foot(:)-c.boom_base(:)-[0;c.swing_z];
        A=[p.L(1);0]+rot(q(2),c.arm_rod)-c.arm_base(:);
        G=[c.arm;0]+c.rocker(:);
        v=rot(q(3),c.lug)-c.rocker(:);
        assert(norm(v)>0 && norm(v)<sum(c.bars))
        h=G+v/2+rot(pi/2,v)*sqrt(c.bars(1)^2/norm(v)^2-0.25);
        assert(det([v h-G])>0)
        L=[norm(B),norm(A),norm(h-c.bucket_base(:))];
        assert(all(L>=c.closed'-1e-9 & L<=c.closed'+c.stroke'+1e-9))
    else
        pts=pin_positions([0 q],j1_linkage(p));
        L=[norm(pts.A2-pts.B1),norm(pts.B2-pts.C1),norm(pts.C2-pts.E1)];
    end
    assert(max(abs(L-r{j,9:11}))<1e-8)
end
disp("24 extremal pose cylinder length comparisons passed")
end
