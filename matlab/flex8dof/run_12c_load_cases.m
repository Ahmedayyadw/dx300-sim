%% Design check 3 - design load cases of the front attachment (static, fast)
% LC1 bucket digging force (ISO 6015 style)  - bucket cylinder at relief, force at the tooth tip
% LC2 arm digging (crowd) force               - arm cylinder at relief, force at the tooth tip
%       -> compared with DX300 sheets: bucket ISO 19,200 kgf (DX300LCA), arm ISO 13,200 kgf (DX300LC-5)
% LC3 pin and cylinder forces while digging at full digging force (soil force on the tip)
% LC4 hydraulic lift capacity at the bucket pin (load point grid), rated = 87 % of hydraulic
% LC5 static force map over the workspace (boom x arm angle), full bucket
% LC6 payload sweep up to overload, at the dump pose
% LC7 swing start/stop at relief torque: sideways (tangential) and centrifugal pin loads
% LC8 relief envelope: boom cylinder pushing at relief at every boom angle (largest possible A1 load)
% LC9 uncertain parameters (from Lab 18, Python): what changes the results most
% Relief: 330 kgf/cm2 = 323.6 bar normal, 350 kgf/cm2 = 343.2 bar power boost (DX300LCA brochure).
% (The dynamic labs use 330 bar, 2 % higher; noted as a limitation.)
if ~exist('do_plots', 'var'), do_plots = true; end
p = dx300_params();  g = pin_geom();
p.relief_swing = 275e5;  p.sat = true;
pN = 330*0.980665e5;  pB = 350*0.980665e5;  p.relief = pN;
pay = 1.27*1800;  kgf = 9.80665;
A = @(i) pi/4*p.cyl(i,1)^2;  Ar = @(i) A(i) - pi/4*p.cyl(i,2)^2;
rng3 = [-129.9 -7.8];  rng4 = [-76.8 54.2];  rng2 = [-47.1 59.3];      % joint ranges (Lesson 4)
P0 = pin_positions(p.q0, g);  Rb = norm(P0.D2 - P0.C4);                % bucket tip radius
fprintf('bucket tip radius C4-D2 = %.3f m\n', Rb);

%% LC1 bucket digging force: tau = p*A_head*|a4|, force at the tip = tau / R_bucket
% Search only on the working side of the linkage dead point (where the bucket moment arm crosses zero,
% Lesson 4): past it the estimated linkage works backwards and the force is meaningless.
q4all = deg2rad(linspace(rng4(1), rng4(2), 800));  a4 = zeros(size(q4all));
for k = 1:numel(q4all), a = cyl_arms([0 0 0 q4all(k)]', p); a4(k) = a(3); end
kd = find(a4 >= 0, 1);  q_dead = q4all(kd);                         % first sign change = dead point
q4s = q4all(q4all <= q_dead - deg2rad(5));  Fb = zeros(size(q4s));
for k = 1:numel(q4s), a = cyl_arms([0 0 0 q4s(k)]', p); Fb(k) = A(3)*abs(a(3))/Rb; end
[FbM, kb] = max(Fb);
fprintf('bucket linkage dead point at q4 = %.1f deg (estimated pins); search stops 5 deg before it\n', rad2deg(q_dead));
fprintf('\nLC1 bucket digging force (bucket cylinder at relief):\n');
fprintf('  model %6.1f kN (%5.0f kgf) normal, %6.1f kN (%5.0f kgf) power boost, at q4 = %.0f deg\n', ...
        pN*FbM/1e3, pN*FbM/kgf, pB*FbM/1e3, pB*FbM/kgf, rad2deg(q4s(kb)));
fprintf('  DX300LCA ISO: 188.3 kN (19,200 kgf) / 200.1 kN (20,400 kgf) -> model/official = %.2f\n', pN*FbM/188.3e3);

%% LC2 arm digging force: tau = p*A_head*|a3|, force at the tip = tau / |B3 -> tip| (bucket at LC1 angle)
q3s = deg2rad(linspace(rng3(1), rng3(2), 400));  Fa = zeros(size(q3s));
for k = 1:numel(q3s)
    q = [0 0 q3s(k) q4s(kb)]';  Pk = pin_positions(q, g);  a = cyl_arms(q, p);
    Fa(k) = A(2)*abs(a(2))/norm(Pk.D2 - Pk.B3);
end
[FaM, ka] = max(Fa);
fprintf('\nLC2 arm digging force (arm cylinder at relief, bucket at the LC1 angle):\n');
fprintf('  model %6.1f kN (%5.0f kgf) normal, %6.1f kN power boost, at q3 = %.0f deg\n', ...
        pN*FaM/1e3, pN*FaM/kgf, pB*FaM/1e3, rad2deg(q3s(ka)));
fprintf('  DX300LC-5 ISO: 129.5 kN (13,200 kgf) / 136.3 kN -> model/official = %.2f\n', pN*FaM/129.45e3);

%% LC3 digging at full force: soil force on the tip, opposing the digging motion (empty bucket, boom -5 deg)
cases3 = {'bucket digging', 4, [0 -5 -60 rad2deg(q4s(kb))];        % each at the angle where its own
          'arm digging', 3, [0 -5 rad2deg(q3s(ka)) rad2deg(q4s(kb))]}; % cylinder is strongest (LC1, LC2)
fprintf('\nLC3 pin and cylinder loads while digging at full force (boom -5 deg, soil force on the tip):\n');
fprintf('  %-15s %8s %9s %8s %8s %8s %8s %8s %8s\n', 'case', 'F_soil', 'boom bar', 'arm bar', ...
        'bkt bar', 'A1 kN', 'B3 kN', 'C4 kN', 'link kN');
for c = 1:2
    q = deg2rad(cases3{c,3})';  J = point_jac(q, g, 'D2');  j = cases3{c,2};
    d = J(:, j-1)/norm(J(:, j-1));                 % tip direction when joint j increases
    % soil resists the digging motion (joint j decreasing), so it pushes the tip along +d
    % (a) digging cylinder at relief, others assumed to hold whatever it takes (upper bound)
    % (b) machine limit: the largest soil force that EVERY cylinder holds within relief
    for mode = 1:2
        lo = 0; hi = 1e6;
        for it = 1:60
            F = (lo + hi)/2;  f = static_pins_ext(q, p, g, F*d');
            if mode == 1, ok = abs(f.p(j-1)) <= pN; else, ok = all(abs(f.p) <= pN); end
            if ok, lo = F; else, hi = F; end
        end
        f = static_pins_ext(q, p, g, lo*d');
        [~, w] = max(abs(f.p));  lbl = {'(a) cylinder', '(b) machine'};  cn = {'boom', 'arm', 'bucket'};
        fprintf('  %-15s %6.1f kN %9.1f %8.1f %8.1f %8.1f %8.1f %8.1f %8.1f   %s\n', ...
                [cases3{c,1}(1:3) ' ' lbl{mode}], lo/1e3, f.p(1)/1e5, f.p(2)/1e5, f.p(3)/1e5, ...
                norm(f.A)/1e3, norm(f.B3)/1e3, norm(f.C4)/1e3, norm(f.link_D1)/1e3, ...
                sprintf('highest: %s %.0f bar', cn{w}, abs(f.p(w))/1e5));
    end
end
fprintf('  (signed pressures: + head side, - rod side. (a) needs other cylinders above relief = their\n');
fprintf('   overload valves would open first; (b) is what the machine can really push in this pose)\n');

%% LC4 hydraulic lift capacity at the bucket pin C4, bucket curled (q4 = -70 deg)
r_lp = [3 4.5 6 7.5 9];  z_lp = [6 4.5 3 1.5 0 -1.5];
l1 = norm(g.LOC.B3);  l2 = norm(g.LOC.C4);  Wcap = nan(numel(z_lp), numel(r_lp));  lim = cell(size(Wcap));
for a_ = 1:numel(z_lp)
    for b_ = 1:numel(r_lp)
        C = [r_lp(b_) - p.r0, z_lp(a_) - p.z0];  dd = norm(C);
        cq = (dd^2 - l1^2 - l2^2)/(2*l1*l2);  if abs(cq) > 1, continue; end
        q3 = -acos(cq);  q2 = atan2(C(2), C(1)) - atan2(l2*sin(q3), l1 + l2*cos(q3));
        if rad2deg(q2) < rng2(1) || rad2deg(q2) > rng2(2) || rad2deg(q3) < rng3(1) || rad2deg(q3) > rng3(2)
            continue;
        end
        q = [0 q2 q3 deg2rad(-70)]';  G = Gvec(q, p);  J = point_jac(q, g, 'C4');
        dtau = J'*[0; kgf];                         % extra torque per kg hung at C4
        [tmn, tmx] = relief_limits(q, p);  Wj = inf(1,2);  nm = {'boom', 'arm'};
        for jj = 1:2
            j = jj + 1;
            if dtau(jj) > 0, Wj(jj) = (tmx(j) - G(j))/dtau(jj); elseif dtau(jj) < 0, Wj(jj) = (tmn(j) - G(j))/dtau(jj); end
        end
        [Wcap(a_, b_), w] = min(Wj);  lim{a_, b_} = nm{w};
    end
end
fprintf('\nLC4 rated hydraulic lift capacity at the bucket pin [t] (87 %% of hydraulic; tipping NOT checked):\n');
fprintf('  height \\ radius'); fprintf(' %8.1f m', r_lp); fprintf('\n');
for a_ = 1:numel(z_lp)
    fprintf('  %6.1f m       ', z_lp(a_));
    for b_ = 1:numel(r_lp)
        if isnan(Wcap(a_, b_)), fprintf(' %10s', '-'); else, fprintf(' %6.1f %-3s', 0.87*Wcap(a_, b_)/1e3, lim{a_, b_}(1:2)); end
    end
    fprintf('\n');
end
fprintf('  (bo / ar = limited by the boom / arm cylinder relief; "-" = outside the reach)\n');

%% LC5 static map over the workspace, full bucket, bucket at -60 deg
q2g = deg2rad(rng2(1):2:rng2(2));  q3g = deg2rad(rng3(1):2:rng3(2));
pf = with_payload(p, pay);  RA = nan(numel(q3g), numel(q2g));  PB = RA;
for a_ = 1:numel(q3g)
    for b_ = 1:numel(q2g)
        q = [0 q2g(b_) q3g(a_) deg2rad(-60)]';  f = static_pins_ext(q, pf, g, [0 0]);
        RA(a_, b_) = norm(f.A)/1e3;  PB(a_, b_) = f.p(1)/1e5;
    end
end
[mx, im] = max(RA(:));  [ia, ib] = ind2sub(size(RA), im);
fprintf('\nLC5 static map, full bucket: A1 pin force %.0f-%.0f kN; largest at boom %.0f deg, arm %.0f deg;\n', ...
        min(RA(:)), mx, rad2deg(q2g(ib)), rad2deg(q3g(ia)));
fprintf('      boom holding pressure %.0f-%.0f bar; poses above relief: %d of %d\n', min(PB(:)), max(PB(:)), ...
        nnz(abs(PB) > pN/1e5), numel(PB));

%% LC6 payload sweep at the dump pose (arm out, bucket open) - static
qd_ = deg2rad([90 50 -70 0])';  pls = 0:100:2.5*pay;  PS = zeros(numel(pls), 3);  FS = zeros(numel(pls), 3);
for k = 1:numel(pls)
    f = static_pins_ext(qd_, with_payload(p, pls(k)), g, [0 0]);
    PS(k,:) = abs(f.p)/1e5;  FS(k,:) = [norm(f.A) norm(f.B3) norm(f.C4)]/1e3;
end
kmax = find(max(PS, [], 2) <= pN/1e5, 1, 'last');
fprintf('\nLC6 payload at the dump pose: full bucket (%.0f kg): boom %.0f bar, A1 %.0f kN;\n', pay, ...
        interp1(pls, PS(:,1), pay), interp1(pls, FS(:,1), pay));
fprintf('      largest payload the cylinders can hold there: %.0f kg (%.1f x full, %.1f m3 at 1800 kg/m3)\n', ...
        pls(kmax), pls(kmax)/pay, pls(kmax)/1800);

%% LC7 swing start/stop at relief torque, and full swing speed
qs = deg2rad([0 15 -40 -60])';  pf = with_payload(p, pay);
tsw = p.relief_swing*p.Dm*p.ig;  M = Mmat(qs, pf);  alpha = tsw/M(1,1);  w = 9.9*2*pi/60;
rc = zeros(1,3);  for i = 1:3, rc(i) = kin(qs, pf, i); end
Ft = zeros(1,3);  Fr = zeros(1,3);
for j = 1:3, Ft(j) = sum(pf.m(j:3).*rc(j:3))*alpha;  Fr(j) = sum(pf.m(j:3).*rc(j:3))*w^2; end
fprintf('\nLC7 swing at relief (%.0f kN m), arm out, full bucket: alpha = %.2f rad/s2 (0-9.9 rpm in %.1f s)\n', ...
        tsw/1e3, alpha, w/alpha);
fprintf('      sideways load  A1 %.1f kN, B3 %.1f kN, C4 %.1f kN (start/stop)\n', Ft/1e3);
fprintf('      outward load   A1 %.1f kN, B3 %.1f kN, C4 %.1f kN (at 9.9 rpm)\n', Fr/1e3);

%% LC8 relief envelope: boom cylinder pushing at relief, every boom angle (arm -80, bucket -60, full)
q2e = deg2rad(rng2(1):1:rng2(2));  RAe = zeros(size(q2e));  RB3 = RAe;  pf = with_payload(p, pay);
for k = 1:numel(q2e)
    q = [0 q2e(k) deg2rad(-80) deg2rad(-60)]';  tau = Gvec(q, pf);
    [~, tmx] = relief_limits(q, pf);  tau(2) = tmx(2);
    f = pin_forces(0, state_with_tau(q, pf, tau), pf, g);
    RAe(k) = norm(f.A)/1e3;  RB3(k) = norm(f.B3)/1e3;
end
[mA, kA] = max(RAe);
fprintf('\nLC8 boom cylinder at relief (%.0f kN): A1 pin up to %.0f kN (at boom %.0f deg), B3 up to %.0f kN\n', ...
        pN*A(1)/1e3, mA, rad2deg(q2e(kA)), max(RB3));
fprintf('      Lab 21 cycle peak A1 = 519 kN -> the relief case is %.2f x the working cycle\n', mA/519.4);

%% LC9 uncertain parameters (Lab 18, Python, economical PD, 20 unseen moves, full bucket, +-20 %)
lab18 = {'oil bulk modulus beta', 'bucket-tip error', 5.46, 8.06, 6.50;
         'beta = 1.0 GPa', 'bucket-tip error', 9.59, 9.59, 6.50;
         'cylinder friction', 'boom-tip error', 0.23, 0.65, 0.42;
         'friction x1.6', 'boom-tip error', 1.20, 1.20, 0.42;
         'centres of mass', 'energy [kJ]', 130.5, 138.7, 134.6;
         'all parameters', 'boom-foot force [kN]', 161.0, 166.0, 164.5};
fprintf('\nLC9 uncertain parameters (Lab 18):\n');
for k = 1:size(lab18, 1)
    fprintf('  %-22s %-22s %7.2f .. %7.2f  (nominal %.2f)\n', lab18{k,:});
end

%% figures
if do_plots
    figure('Name', 'DC3 digging forces', 'Color', 'w');
    subplot(1,2,1); plot(rad2deg(q4s), pN*Fb/1e3, 'LineWidth', 1.5); hold on; grid on;
    plot(rad2deg([q_dead q_dead]), [0 250], 'r:');
    plot(rad2deg(q4s([1 end])), [188.3 188.3], 'k--'); xlabel('bucket angle q4 [deg]'); ylabel('force at tip [kN]');
    title('LC1 bucket digging force'); legend('model (323.6 bar)', 'dead point', 'DX300LCA ISO 188.3 kN', 'Location', 'south');
    subplot(1,2,2); plot(rad2deg(q3s), pN*Fa/1e3, 'LineWidth', 1.5); hold on; grid on;
    plot(rad2deg(q3s([1 end])), [129.5 129.5], 'k--'); xlabel('arm angle q3 [deg]'); ylabel('force at tip [kN]');
    title('LC2 arm digging force'); legend('model (323.6 bar)', 'DX300LC-5 ISO 129.5 kN', 'Location', 'south');
    figure('Name', 'DC3 workspace map', 'Color', 'w');
    subplot(1,2,1); contourf(rad2deg(q2g), rad2deg(q3g), RA, 12); colorbar; xlabel('boom q2 [deg]');
    ylabel('arm q3 [deg]'); title('LC5 A1 pin force [kN], full bucket');
    subplot(1,2,2); contourf(rad2deg(q2g), rad2deg(q3g), abs(PB), 12); colorbar; xlabel('boom q2 [deg]');
    ylabel('arm q3 [deg]'); title('LC5 boom holding pressure [bar]');
    figure('Name', 'DC3 payload and relief envelope', 'Color', 'w');
    subplot(1,2,1); plot(pls, PS, 'LineWidth', 1.4); hold on; grid on; plot(pls([1 end]), [1 1]*pN/1e5, 'k--');
    plot([pay pay], [0 pN/1e5], 'k:'); xlabel('payload [kg]'); ylabel('pressure [bar]');
    legend('boom', 'arm', 'bucket', 'relief', 'full bucket', 'Location', 'northwest'); title('LC6 payload, dump pose');
    subplot(1,2,2); plot(rad2deg(q2e), RAe, rad2deg(q2e), RB3, 'LineWidth', 1.4); hold on; grid on;
    plot(rad2deg(q2e([1 end])), [519.4 519.4], 'k--'); xlabel('boom q2 [deg]'); ylabel('pin force [kN]');
    legend('A1', 'B3', 'Lab 21 cycle peak A1', 'Location', 'southwest'); title('LC8 boom cylinder at relief');
end

if exist('light_figures', 'file'), light_figures; end
