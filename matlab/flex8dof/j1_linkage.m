function g=j1_linkage(p)
% Map estimated cylinder geometry into the actual L25 kinematic frames.
% Preserve lever vectors relative to pivots when changing link lengths.
g=pin_geom();
b=p.pins_ab;
rot=@(t,v) v*[cos(t) sin(t);-sin(t) cos(t)];
g.LOC.A2=p.pins.B;
g.LOC.B1=rot(-p.pins.thref,p.pins.Cref);
g.LOC.B3=[p.L(1),0];
g.LOC.C4=[p.L(2),0];
g.LOC.D2=[p.L(3),0];
g.LOC.B2=g.LOC.B3+rot(-g.REF.boom,b.B2-b.B3);
a=g.REF.boom+b.q3_ref;
for key={'C2','C3'}
    k=key{1};
    g.LOC.(k)=g.LOC.C4+rot(-a,b.(k)-b.C4);
end
g.LOC.C1=rot(-a,b.C1-b.B3);
g.LOC.E1_arm=g.LOC.C4+rot(-a,b.E1-b.C4);
g.LOC.D1=rot(-a-b.q4_ref,b.D1-b.C4);
end
