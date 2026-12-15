%% Design check 2 - what each force is made of over the working cycle
% Link-side equation of motion (Lesson 8): spring torque s = M(q)*qdd + h(q,qd) + G(q)
%   G        gravity (weight of links + payload)
%   M*qdd    inertia (speeding up / slowing down)
%   h        centrifugal + Coriolis (already moving, e.g. while swinging)
% Each part is turned into a cylinder force (divided by the moment arm, Lesson 4); the swing stays a
% torque. Check: the three parts add up to the cylinder force of forces.m at every sample.
% Uses the run_10_cycle workspace (runs it if needed).
if ~exist('X', 'var') || ~exist('pr', 'var')
    do_plots = false;  run_10_cycle;
end
parts = zeros(N, 4, 3);   % (sample, joint, [gravity inertia centrifugal/Coriolis]); joints 2-4 as force
total = zeros(N, 4);  err = 0;
for i = 1:N
    pp = with_payload(p0, PAY(i));  xi = X(i,:)';  q = xi(1:4);  qd = xi(5:8);
    xd = dyn_flex(T(i), xi, pp);  qdd = xd(5:8);
    Gq = Gvec(q, pp);  Iq = Mmat(q, pp)*qdd;  Hq = hvec(q, qd, pp);
    sc = [1, cyl_arms(q, pp)];                             % swing: torque; others: force = tau/arm
    parts(i,:,1) = Gq'./sc;  parts(i,:,2) = Iq'./sc;  parts(i,:,3) = Hq'./sc;
    total(i,:) = sum(squeeze(parts(i,:,:)), 2)';
    s = kvec(q, pp)*(xi(9:12) - q) + pp.D*(xi(13:16) - qd);
    err = max(err, max(abs(total(i,:) - (s'./sc))./max(1, abs(s'./sc))));
end
fprintf('check: G + M*qdd + h = spring force at every sample, max relative error %.1e\n', err);
names = {'swing [kN m]', 'boom cyl [kN]', 'arm cyl [kN]', 'bucket cyl [kN]'};
fprintf('\npeak |part| per phase: gravity / inertia / centrifugal+Coriolis\n');
fprintf('%-15s', 'phase'); for j = 1:4, fprintf(' %24s', names{j}); end; fprintf('\n');
for s_ = 1:numel(ref.seg)
    m = T >= ref.seg(s_).t_start - 1e-9 & T <= ref.seg(s_).t_end + 1e-9;
    fprintf('%-15s', ref.seg(s_).name);
    for j = 1:4
        pk = max(abs(squeeze(parts(m, j, :))), [], 1)/1e3;
        fprintf('   %6.1f / %6.1f / %6.1f', pk(1), pk(2), pk(3));
    end
    fprintf('\n');
end
if ~exist('do_plots', 'var') || do_plots
    figure('Name', 'DC2 force decomposition', 'Color', 'w');
    tb = [ref.seg.t_start];  nm = strrep({ref.seg.name}, '_', ' ');
    for j = 1:4
        subplot(4, 1, j); hold on; grid on;
        plot(T, parts(:,j,1)/1e3, 'LineWidth', 1.3, 'Color', [0.10 0.45 0.85]);
        plot(T, parts(:,j,2)/1e3, 'LineWidth', 1.3, 'Color', [0.90 0.40 0.10]);
        plot(T, parts(:,j,3)/1e3, 'LineWidth', 1.3, 'Color', [0.00 0.65 0.50]);
        plot(T, total(:,j)/1e3, 'k', 'LineWidth', 0.8);
        ylabel(names{j});
        if j == 1, phase_lines(tb, nm); legend('gravity', 'inertia', 'centrifugal + Coriolis', 'total', ...
                   'Location', 'eastoutside'); else, phase_lines(tb, {}); end
    end
    xlabel('Time [s]');
end

if exist('light_figures', 'file'), light_figures; end
