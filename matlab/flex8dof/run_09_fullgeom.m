%% Step 5 in MATLAB - full arm/bucket geometry (pins of the Simscape model, Design A)
% Expected (Python dx300sim/flex8dof.py, checked by tests/test_flex8dof_forces.py):
%   moment arms at q0  [ 0.7711  -1.0320  -0.5013 ] m
%   stiffness at q0    [ 2.4028e7  5.1620e7  3.7579e7  1.2113e7 ] N m/rad
%   natural freq. at q0  1.722 / 3.106 / 7.987 / 28.670 Hz
%   relief torque limits at q0 [kN m]  max [110.1 783.4 306.9 149.4], min [-110.1 -422.7 -601.8 -254.7]
clear; clc;
p = dx300_params();  q = p.q0;
arms = cyl_arms(q, p);  K = kvec(q, p);
dG = zeros(4); e = 1e-6;
for j = 1:4, d = zeros(4,1); d(j) = e; dG(:,j) = (Gvec(q+d,p) - Gvec(q-d,p))/(2*e); end
f = sort(sqrt(abs(eig(K + dG, Mmat(q,p)))))/(2*pi);
p.relief = 330e5;  p.relief_swing = 275e5;  [tmin, tmax] = relief_limits(q, p);
fprintf('moment arms   [%.4f %.4f %.4f] m\n', arms);
fprintf('stiffness     [%.4e %.4e %.4e %.4e] N m/rad\n', diag(K));
fprintf('natural freq. %.3f / %.3f / %.3f / %.3f Hz\n', f);
fprintf('relief max [%.1f %.1f %.1f %.1f], min [%.1f %.1f %.1f %.1f] kN m\n', tmax/1e3, tmin/1e3);
