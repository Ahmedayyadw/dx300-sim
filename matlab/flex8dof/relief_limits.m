function [tmin,tmax] = relief_limits(q,p)
% Drive-torque limits set by the relief valves (rod/head side at relief, other side at 0).
%   cylinders: tau = p_relief * area * moment arm;  swing: tau = p_swing * Dm * ig
arms = cyl_arms(q, p);        % signed (step 5): pick head or rod side for each torque sign
tmax = zeros(4,1); tmin = zeros(4,1);
tmax(1) =  p.relief_swing*p.Dm*p.ig;  tmin(1) = -tmax(1);
for i = 1:3
    AA = pi/4*p.cyl(i,1)^2;  AB = AA - pi/4*p.cyl(i,2)^2;
    push = p.relief*AA*abs(arms(i));  pull = p.relief*AB*abs(arms(i));
    if arms(i) >= 0, tmax(i+1) = push; tmin(i+1) = -pull; else, tmax(i+1) = pull; tmin(i+1) = -push; end
end
end
