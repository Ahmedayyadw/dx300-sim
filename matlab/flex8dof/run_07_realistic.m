%% Step 4 - realistic commands + relief-valve limits
% Same moves as run_02/run_06 (boom +5 deg @1 s, swing +10 deg @3 s), but
%  - commands are ramps at the DX300 top speeds:
%      boom  106.4 deg in 3.9 s (full stroke, boom-up time, DX300LC shop manual) = 27.3 deg/s (DERIVED)
%      swing 9.9 rpm = 59.4 deg/s (DX300LCA brochure)
%  - drive torques are limited by the reliefs: 330 bar (boom/arm/bucket), 275 bar (swing)
clear; clc; close all;
p = dx300_params();
p.relief = 330e5;  p.relief_swing = 275e5;  p.sat = true;
wb = deg2rad(106.4/3.9);  ws = deg2rad(9.9*6);                 % top speeds [rad/s]
ramp = @(t,t0,ang,w) sign(ang)*min(max(t-t0,0)*w, abs(ang));
p.ref = @(t) [ramp(t,3,deg2rad(10),ws); ramp(t,1,deg2rad(5),wb); 0; 0];
[tmin,tmax] = relief_limits(p.q0,p);
fprintf('Relief torque limits at q0 [kN m]: swing %.1f, boom %.1f/%.1f, arm %.1f/%.1f, bucket %.1f/%.1f\n', ...
    tmax(1)/1e3, tmax(2)/1e3, tmin(2)/1e3, tmax(3)/1e3, tmin(3)/1e3, tmax(4)/1e3, tmin(4)/1e3);
x0 = [p.q0; zeros(4,1); p.th0; zeros(4,1)];  tt = 0:0.005:6;
[t,x] = ode15s(@(t,x) dyn_flex(t,x,p), tt, x0, odeset('RelTol',1e-6,'AbsTol',1e-8,'MaxStep',0.01));
n = numel(t); F = zeros(n,3); P = zeros(n,3); dps = zeros(n,1); R = zeros(n,3,3);
for k = 1:n
    f = forces(t(k), x(k,:)', p);  F(k,:) = f.F; P(k,:) = f.p; dps(k) = f.dps; R(k,:,:) = f.R;
end
nm = {'boom','arm','bucket'};
for i = 1:3
    fprintf('%-6s force %7.1f .. %7.1f kN, pressure %6.1f .. %6.1f bar\n', nm{i}, ...
        min(F(:,i))/1e3, max(F(:,i))/1e3, min(P(:,i))/1e5, max(P(:,i))/1e5);
end
fprintf('swing motor dp %.1f .. %.1f bar\n', min(dps)/1e5, max(dps)/1e5);
jn = {'boom foot','boom-arm','arm-bucket'};
for j = 1:3, fprintf('%-10s |R| max %.1f kN\n', jn{j}, max(vecnorm(squeeze(R(:,j,:)),2,2))/1e3); end
fprintf('final boom %.2f deg, swing %.2f deg\n', rad2deg(x(end,2)), rad2deg(x(end,1)));
figure('Name','Realistic commands');
subplot(3,1,1); plot(t,rad2deg(x(:,1:2))); grid on; ylabel('angle [deg]'); legend('swing','boom');
subplot(3,1,2); plot(t,P/1e5, t,dps/1e5); yline([330 -330],'r--'); grid on; ylabel('pressure [bar]'); legend([nm {'swing motor','relief'}]);
subplot(3,1,3); hold on; grid on
for j = 1:3, plot(t, vecnorm(squeeze(R(:,j,:)),2,2)/1e3); end
ylabel('|joint resultant| [kN]'); xlabel('t [s]'); legend(jn);
