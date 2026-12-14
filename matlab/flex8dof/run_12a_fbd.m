%% Design check 1 - free-body diagrams of boom, arm and bucket
% Every force on each link, drawn to scale with its value: pins, cylinders, linkage, weight, and the
% inertia force -m*a (dashed). Two cases side by side:
%   (1) at rest, start pose q = (0, 30, -80, -60) deg, empty bucket    (statics, Lesson 7)
%   (2) the worst instant of the Lab 21 cycle: maximum boom-foot pin force (end of the dump, full bucket)
% Each title shows the sum of forces on that link: ~0 kN = the diagram is in balance (Newton).
% Uses the run_10_cycle workspace (runs it if needed).
if ~exist('X', 'var') || ~exist('FP', 'var')
    do_plots = false;  run_10_cycle;
end
g = pin_geom();
% case 1: at rest, empty
pr0 = with_payload(p0, 0);
x0 = [pr0.q0; zeros(4,1); pr0.q0 + kvec(pr0.q0, pr0) \ Gvec(pr0.q0, pr0); zeros(4,1)];
cases(1).x = x0;  cases(1).p = pr0;  cases(1).t = 0;
cases(1).name = 'At rest, start pose, empty bucket';
% case 2: worst instant of the cycle (maximum force at pin A1)
[~, iw] = max(FP(:,1));
cases(2).x = X(iw,:)';  cases(2).p = with_payload(p0, PAY(iw));  cases(2).t = T(iw);
[~, ~, kw] = cycle_eval(ref, T(iw));
cases(2).name = sprintf('Worst instant: t = %.2f s (%s), payload %.0f kg', T(iw), ...
                        strrep(ref.seg(kw).name, '_', ' '), PAY(iw));
for c = 1:2
    q = cases(c).x(1:4);
    f = pin_forces(cases(c).t, cases(c).x, cases(c).p, g);
    Lc = link_loads(q, f, cases(c).p, g);
    cases(c).L = Lc;
    fprintf('\n%s\n', cases(c).name);
    for k = 1:3
        fprintf('  %-7s', Lc(k).name);
        for j = 1:numel(Lc(k).F), fprintf('  %s %.1f kN', Lc(k).F(j).name, norm(Lc(k).F(j).v)/1e3); end
        fprintf('   | sum %.3f kN\n', Lc(k).residual/1e3);
    end
end
if ~exist('do_plots', 'var') || do_plots
    for c = 1:2
        figure('Name', sprintf('DC1 free-body diagrams - case %d', c), 'Color', 'w');
        for k = 1:3
            Lk = cases(c).L(k);  Fm = max(arrayfun(@(F) norm(F.v), Lk.F));
            span = max(range(Lk.outline));                   % arrows up to 60 % of the link size
            fbd_plot(subplot(1, 3, k), Lk, Fm/(0.6*span), Lk.name);
        end
        sgtitle_compat(cases(c).name);
    end
end

if exist('light_figures', 'file'), light_figures; end
