%% Step 3 - cylinder forces, chamber pressures and joint resultant forces
% Same motion as run_02 (boom +5 deg @1 s, swing +10 deg @3 s).
% Python check (check_forces_python.py):
%   t = 0 (static): boom-foot vertical resultant 44.15 kN = total front weight,
%                   boom cylinders 259.9 kN / 84.4 bar head side
%   peaks: boom 422 bar, swing motor 1875 bar -> ABOVE the 330 / 275 bar reliefs,
%   because the step references are far faster than the real machine (see README).
clear; clc; close all;
p  = dx300_params();
x0 = [p.q0; zeros(4,1); p.th0; zeros(4,1)];
tt = 0:0.005:6;
[t,x] = ode15s(@(t,x) dyn_flex(t,x,p), tt, x0, odeset('RelTol',1e-6,'AbsTol',1e-8));
n = numel(t); F = zeros(n,3); P = zeros(n,3); dps = zeros(n,1); R = zeros(n,3,3);
for k = 1:n
    f = forces(t(k), x(k,:)', p);
    F(k,:) = f.F; P(k,:) = f.p; dps(k) = f.dps; R(k,:,:) = f.R;
end
fprintf('Static: boom-foot vertical %.2f kN (weight %.2f kN), boom cyl %.1f kN, %.1f bar\n', ...
    R(1,1,3)/1e3, sum(p.m)*p.g/1e3, F(1,1)/1e3, P(1,1)/1e5);
nm = {'boom','arm','bucket'};
for i = 1:3
    fprintf('%-6s force %7.1f .. %7.1f kN, pressure %6.1f .. %6.1f bar\n', nm{i}, ...
        min(F(:,i))/1e3, max(F(:,i))/1e3, min(P(:,i))/1e5, max(P(:,i))/1e5);
end
fprintf('swing motor dp %.1f .. %.1f bar\n', min(dps)/1e5, max(dps)/1e5);
jn = {'boom foot','boom-arm','arm-bucket'};
figure('Name','Forces');
subplot(3,1,1); plot(t,F/1e3); grid on; ylabel('cylinder force [kN]'); legend(nm);
subplot(3,1,2); plot(t,P/1e5); yline([330 -330],'r--'); grid on; ylabel('pressure [bar]'); legend([nm {'relief'}]);
subplot(3,1,3); hold on; grid on
for j = 1:3, plot(t, vecnorm(squeeze(R(:,j,:)),2,2)/1e3); end
ylabel('|joint resultant| [kN]'); xlabel('t [s]'); legend(jn);
