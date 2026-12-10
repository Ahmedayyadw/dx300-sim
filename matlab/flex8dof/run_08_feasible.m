%% Step 6 - feasible commands: speed AND acceleration limits (no overshoot)
% run_07 ramps jump to full speed at once, so the swing hits its relief while
% accelerating and braking and overshoots to ~12.5 deg. Here each command is a
% trapezoidal profile whose acceleration stays below what the relief can give:
%   a_max = 0.7 * (tau_relief - tau_gravity) / (M_jj + J_jj)   at the start pose
% Python check (check_feasible_python.py): see README Step 6.
clear; clc; close all;
p = dx300_params();
p.relief = 330e5;  p.relief_swing = 275e5;  p.sat = true;
M0 = Mmat(p.q0,p);  [~,tmax] = relief_limits(p.q0,p);
as = 0.7*tmax(1)/(M0(1,1)+p.J(1,1));                       % swing [rad/s^2]
ab = 0.7*(tmax(2)-p.tau0(2))/(M0(2,2)+p.J(2,2));           % boom up [rad/s^2]
vs = deg2rad(9.9*6);  vb = deg2rad(106.4/3.9);              % top speeds
fprintf('a_max: swing %.1f deg/s^2, boom %.1f deg/s^2\n', rad2deg(as), rad2deg(ab));
p.ref = @(t) [trapref(t,3,deg2rad(10),vs,as); trapref(t,1,deg2rad(5),vb,ab); 0; 0];
x0 = [p.q0; zeros(4,1); p.th0; zeros(4,1)];  tt = 0:0.005:6;
[t,x] = ode15s(@(t,x) dyn_flex(t,x,p), tt, x0, odeset('RelTol',1e-6,'AbsTol',1e-8,'MaxStep',0.01));
n = numel(t); P = zeros(n,3); dps = zeros(n,1); R = zeros(n,3,3);
for k = 1:n, f = forces(t(k), x(k,:)', p); P(k,:) = f.p; dps(k) = f.dps; R(k,:,:) = f.R; end
fprintf('boom pressure %.1f .. %.1f bar, swing motor %.1f .. %.1f bar\n', min(P(:,1))/1e5, max(P(:,1))/1e5, min(dps)/1e5, max(dps)/1e5);
fprintf('swing max %.2f deg (overshoot %.2f deg), boom max %.2f deg\n', rad2deg(max(x(:,1))), rad2deg(max(x(:,1)))-10, rad2deg(max(x(:,2))));
fprintf('boom-foot |R| max %.1f kN; final swing %.2f, boom %.2f deg\n', max(vecnorm(squeeze(R(:,1,:)),2,2))/1e3, rad2deg(x(end,1)), rad2deg(x(end,2)));
ref = cell2mat(arrayfun(@(s) p.ref(s), t', 'uni', 0))';
figure('Name','Feasible commands');
subplot(2,1,1); plot(t,rad2deg(x(:,1:2)), t,rad2deg(ref(:,1:2)+p.q0(1:2)'),'--'); grid on
ylabel('angle [deg]'); legend('swing','boom','swing cmd','boom cmd');
subplot(2,1,2); plot(t,P(:,1)/1e5, t,dps/1e5); yline([330 275 -275],'r--'); grid on
ylabel('pressure [bar]'); xlabel('t [s]'); legend('boom','swing motor','relief');
