function [tmin,tmax] = relief_limits(q,p)
% Drive-torque limits set by the relief valves (rod/head side at relief, other side at 0).
%   cylinders: tau = p_relief * area * moment arm;  swing: tau = p_swing * Dm * ig
arms = [boom_arm(q(2),p), p.cyl(2,4), p.cyl(3,4)];       % arm/bucket moment arms (PH)
tmax = zeros(4,1); tmin = zeros(4,1);
tmax(1) =  p.relief_swing*p.Dm*p.ig;  tmin(1) = -tmax(1);
for i = 1:3
    AA = pi/4*p.cyl(i,1)^2;  AB = AA - pi/4*p.cyl(i,2)^2;
    tmax(i+1) =  p.relief*AA*abs(arms(i));
    tmin(i+1) = -p.relief*AB*abs(arms(i));
end
end
