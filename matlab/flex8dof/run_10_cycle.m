%% Lab 21 in MATLAB - full working cycle of the 8-DOF model, all forces (no soil forces)
% dig -> lift -> swing to truck -> dump -> swing back, payload 2286 kg from the lift to the dump.
% Boom: economical PD of the boom paper (sampled every 0.05 s); swing/arm/bucket: the model's own
% actuator loop tracking the cycle. Same model, waypoints and controller as rl/21_flex8dof_cycle.py.
% Prints the peak values per phase next to the Python results and plots angles, pressures, forces.
%
% Python reference (rl/21_flex8dof_cycle_phases.csv, commit a0cb316):
%   phase           boom bar  arm bar  swing bar  A1 kN  boom cyl kN  B3 kN  C4 kN  arm cyl kN
%   dig               80.1     25.9      0.0      222.4    246.6      46.7   22.4    31.1
%   lift             144.5     81.6      0.0      380.8    444.9     102.2   85.6    73.5
%   swing_to_truck   158.9     79.1    228.1      422.8    489.0     100.1   57.0    71.3
%   dump             190.4    140.0     53.9      519.4    586.3     153.5   50.9   126.2
%   swing_back       178.0    141.8    234.8      483.2    548.0     151.6   29.4   125.5
%   energy: drive 453.3 kJ, recoverable 293.0 kJ, cycle 23.86 s
if ~exist('do_plots', 'var'), do_plots = true; end
p = dx300_params();
p.relief = 330*0.980665e5;  p.relief_swing = 275e5;  p.sat = true;   % 330 kgf/cm2 = 323.6 bar
p.boom_losses = true;  p.Fc = 1900;  p.cv = 2500;  p.v_eps = 1e-3;     % boom friction (ESTIMATED)
p.Q = 494/60e3;  p.c_flow = 1e8;                                        % pump flow (official), throttle
pay = 1.27*1800;                                                        % full bucket [kg]
wps = struct('name',   {'dig_start', 'dig', 'lift', 'swing_to_truck', 'dump', 'swing_back'}, ...
             'q_deg',  {[0 -5 -60 0], [0 -5 -105 -70], [0 50 -100 -70], [90 50 -100 -70], ...
                        [90 50 -70 0], [0 -5 -60 0]}, ...
             'payload', {0, 0, pay, pay, pay, 0});
if ~exist('speed_factor', 'var'), speed_factor = 1; end                 % run_12d_speed.m sets 0.5 / 1 / 1.5
ref = cycle_ref(wps, speed_factor*[0.40 0.30 0.25 0.50], speed_factor^2*[0.25 0.50 0.60 1.00], 0.5);
g = pin_geom();
k_ref = p.relief*pi/4*p.cyl(1,1)^2*abs(boom_arm(0, p));               % 912 kN m (boom paper)
dt = 0.05;  fine = 0.01;  m_sub = round(dt/fine);

% ---- simulate ---------------------------------------------------------------------------
p0 = p;
[q0, ~] = cycle_eval(ref, 0);  p = with_payload(p0, ref.seg(1).payload);
G0 = Gvec(q0, p);  x = [q0; zeros(4,1); q0 + kvec(q0, p) \ G0; zeros(4,1)];
n = round(ref.T/dt);  N = n*m_sub + 1;
T = zeros(N,1);  X = zeros(N,16);  UB = zeros(N,1);  PAY = zeros(N,1);
X(1,:) = x';  UB(1) = G0(2);  PAY(1) = ref.seg(1).payload;  kseg = 1;
opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8);
tic;
for k = 0:n-1
    t0 = k*dt;
    [~, ~, ks] = cycle_eval(ref, t0 + 1e-9);
    if ks ~= kseg, kseg = ks;  p = with_payload(p0, ref.seg(ks).payload); end
    [qr, qdr] = cycle_eval(ref, t0);
    G = Gvec(x(1:4), p);
    ub = k_ref*(0.8*(qr(2) - x(2)) + 0.8*(qdr(2) - x(6))) + G(2);
    p.tau_fn = @(t, xx, pp) cycle_tau(t, xx, pp, ref, ub);
    [ts, ys] = ode15s(@(t, xx) dyn_flex(t, xx, p), t0:fine:t0 + dt, x, opts);
    x = ys(end,:)';
    r = k*m_sub + (2:m_sub+1);
    T(r) = ts(2:end);  X(r,:) = ys(2:end,:);  UB(r) = ub;  PAY(r) = ref.seg(kseg).payload;
end
fprintf('simulated %.2f s of cycle in %.0f s\n', ref.T, toc);

% ---- forces at every sample ---------------------------------------------------------------
pr = zeros(N,4);  tipz = zeros(N,1);  Pw = zeros(N,4);
keys = {'A', 'boom_cyl', 'B3', 'arm_cyl', 'C4', 'bkt_cyl', 'rocker_C3', 'link_D1'};
FP = zeros(N, numel(keys));
for i = 1:N
    pp = with_payload(p0, PAY(i));                                     % no tau_fn: link side only
    xi = X(i,:)';
    f = pin_forces(T(i), xi, pp, g);
    pr(i,:) = [f.p f.dps]/1e5;
    for j = 1:numel(keys), FP(i,j) = norm(f.(keys{j}))/1e3; end
    [~, z] = kin(xi(1:4), pp, 4);  tipz(i) = z;
    ta = cycle_tau(T(i), xi, pp, ref, UB(i));
    [tmn, tmx] = relief_limits(xi(1:4), pp);  ta = min(max(ta, tmn), tmx);
    ta(2) = ta(2) - boom_losses(xi(1:4), xi(14), pp);
    Pw(i,:) = (ta.*xi(13:16))'/1e3;                                     % actuator power [kW]
end

% ---- per-phase peaks and energy -----------------------------------------------------------
fprintf('\n%-15s %8s %8s %9s %7s %11s %7s %7s %10s\n', 'phase', 'boom bar', 'arm bar', 'swing bar', ...
        'A1 kN', 'boom cyl kN', 'B3 kN', 'C4 kN', 'arm cyl kN');
Ed = 0;  Er = 0;
for s = 1:numel(ref.seg)
    m = T >= ref.seg(s).t_start - 1e-9 & T <= ref.seg(s).t_end + 1e-9;
    pk = max(abs(pr(m,:)), [], 1);  fk = max(FP(m,:), [], 1);
    fprintf('%-15s %8.1f %8.1f %9.1f %7.1f %11.1f %7.1f %7.1f %10.1f\n', ref.seg(s).name, ...
            pk(1), pk(2), pk(4), fk(1), fk(2), fk(3), fk(5), fk(4));
    for j = 1:4
        Ed = Ed + trapz(T(m), max(Pw(m,j), 0));  Er = Er + trapz(T(m), max(-Pw(m,j), 0));
    end
end
fprintf('energy: drive %.1f kJ, recoverable %.1f kJ, cycle %.2f s\n', Ed, Er, ref.T);

% ---- figures ------------------------------------------------------------------------------
if do_plots
    tb = [ref.seg.t_start];  nm = strrep({ref.seg.name}, '_', ' ');
    figure('Name', 'Lab 21 - motion');
    subplot(3,1,[1 2]); plot(T, rad2deg(X(:,1:4)), 'LineWidth', 1.4); grid on;
    ylabel('Joint angle [deg]'); legend('swing', 'boom', 'arm', 'bucket', 'Location', 'eastoutside');
    title('Lab 21: full working cycle'); phase_lines(tb, nm);
    subplot(3,1,3); plot(T, tipz, 'k', 'LineWidth', 1.4); grid on;
    ylabel('Tip height [m]'); xlabel('Time [s]'); phase_lines(tb, {});
    figure('Name', 'Lab 21 - pressures');
    plot(T, abs(pr), 'LineWidth', 1.3); hold on; plot(T([1 end]), [330 330], 'k--'); grid on;
    ylabel('|Pressure| [bar]'); xlabel('Time [s]'); phase_lines(tb, nm);
    legend('boom cylinders', 'arm cylinder', 'bucket cylinder', 'swing motor', 'relief 330 bar', ...
           'Location', 'eastoutside');
    figure('Name', 'Lab 21 - pin and cylinder forces');
    plot(T, FP(:,1:6), 'LineWidth', 1.3); grid on;
    ylabel('Force [kN]'); xlabel('Time [s]'); phase_lines(tb, nm);
    legend('boom-foot pin A1', 'boom cylinders', 'boom-arm pin B3', 'arm cylinder', ...
           'arm-bucket pin C4', 'bucket cylinder', 'Location', 'eastoutside');
end


if exist('light_figures', 'file'), light_figures; end
