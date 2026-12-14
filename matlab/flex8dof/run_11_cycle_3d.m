%% Lab 21 in 3D - animation of the working cycle from run_10_cycle.m
% Draws the machine from the model's pin geometry (pin_positions.m), turns the upper structure with
% the swing angle, and colours each cylinder by its pressure (blue 0 bar -> red 330 bar relief).
% The title shows time, phase, boom pressure and the boom-foot pin force.
% Run run_10_cycle first (or this script runs it for you). Options, set before running:
%   step = 5;          % draw every 5th sample (0.05 s); 1 = every sample
%   speed = 1;         % 1 = real time, 2 = twice as fast
%   make_video = false % true: also writes lab21_cycle_3d.avi (MATLAB VideoWriter, works on Linux)
% Machine body boxes (tracks, upper structure, cab) and the truck are for orientation only,
% approximate sizes, not part of the model.
if ~exist('X', 'var') || ~exist('ref', 'var')
    do_plots = false;  run_10_cycle;
end
if ~exist('step', 'var'), step = 5; end
if ~exist('speed', 'var'), speed = 1; end
if ~exist('make_video', 'var'), make_video = false; end
g = pin_geom();  r0 = p0.r0;  z0 = p0.z0;
to3 = @(P, q1) [(r0 + P(1))*cos(q1), (r0 + P(1))*sin(q1), z0 + P(2)];   % plane (r, z) -> 3D

fig = figure('Name', 'Lab 21 - 3D cycle', 'Color', 'w');
ax = axes(fig); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); view(ax, 35, 22);
xlim(ax, [-5 11]); ylim(ax, [-5 11]); zlim(ax, [-3.5 7]);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
patch(ax, [-5 11 11 -5], [-5 -5 11 11], [0 0 0 0], [0.85 0.82 0.75], 'FaceAlpha', 0.35, 'EdgeColor', 'none');
draw_box(ax, [-2.45 2.45], [-1.6 1.6], [0 1.0], [0.25 0.25 0.25], 1);              % tracks
draw_box(ax, [-1.5 1.5], [6.5 11], [0 2.6], [0.55 0.65 0.75], 0.6);                % truck at 90 deg
upper = hgtransform('Parent', ax);
draw_box(upper, [-3.0 1.2], [-1.45 1.45], [1.0 2.4], [0.95 0.65 0.15], 1);          % upper structure
draw_box(upper, [-0.3 1.1], [0.35 1.45], [2.4 3.5], [0.95 0.65 0.15], 1);           % cab
draw_box(upper, [-3.0 -2.2], [-1.45 1.45], [1.0 2.7], [0.4 0.4 0.4], 1);            % counterweight
cmap = jet(256);
h.boom = plot3(ax, nan, nan, nan, '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 9);
h.arm  = fill3(ax, nan(1,5), nan(1,5), nan(1,5), [0.45 0.45 0.45]);
h.bkt  = fill3(ax, nan(1,4), nan(1,4), nan(1,4), [0.6 0.6 0.6]);
h.cyl  = cell(3,1);
for j = 1:3, h.cyl{j} = plot3(ax, nan, nan, nan, '-', 'LineWidth', 6); end
h.link = plot3(ax, nan, nan, nan, '-', 'Color', [0.2 0.2 0.2], 'LineWidth', 3);
h.pins = plot3(ax, nan, nan, nan, 'o', 'MarkerSize', 4, 'MarkerFaceColor', 'w', 'Color', 'k');
h.path = plot3(ax, nan, nan, nan, ':', 'Color', [0.1 0.4 0.8], 'LineWidth', 1.2);
colormap(ax, cmap); caxis(ax, [0 330]); cb = colorbar(ax); ylabel(cb, 'Cylinder pressure [bar]');
if make_video, vw = VideoWriter('lab21_cycle_3d.avi', 'Motion JPEG AVI'); vw.FrameRate = round(1/(fine*step)); open(vw); end
tipP = nan(N, 3);
for i = 1:step:N
    q = X(i, 1:4)';  q1 = q(1);  P = pin_positions(q, g);
    set(upper, 'Matrix', [cos(q1) -sin(q1) 0 0; sin(q1) cos(q1) 0 0; 0 0 1 0; 0 0 0 1]);
    c = @(n) to3(P.(n), q1);
    b = [c('A'); c('B1'); c('B2'); c('B3')];
    set(h.boom, 'XData', b([1 2 4 3 1],1), 'YData', b([1 2 4 3 1],2), 'ZData', b([1 2 4 3 1],3));
    a = [c('C1'); c('C2'); c('C4'); c('C3'); c('B3')];
    set(h.arm, 'XData', a(:,1), 'YData', a(:,2), 'ZData', a(:,3));
    k = [c('C4'); c('D1'); c('D2'); 0.5*(c('C4') + c('D2')) + [0 0 -0.25]];
    set(h.bkt, 'XData', k(:,1), 'YData', k(:,2), 'ZData', k(:,3));
    ends = {{'A2','B1'}, {'B2','C1'}, {'C2','E1'}};
    for j = 1:3
        e = [c(ends{j}{1}); c(ends{j}{2})];
        ci = max(1, min(256, round(abs(pr(i,j))/330*255) + 1));
        set(h.cyl{j}, 'XData', e(:,1), 'YData', e(:,2), 'ZData', e(:,3), 'Color', cmap(ci,:));
    end
    l = [c('C3'); c('E1'); c('D1')];
    set(h.link, 'XData', l(:,1), 'YData', l(:,2), 'ZData', l(:,3));
    pp = [c('A'); c('A2'); c('B1'); c('B2'); c('B3'); c('C1'); c('C2'); c('C3'); c('C4'); c('E1'); c('D1')];
    set(h.pins, 'XData', pp(:,1), 'YData', pp(:,2), 'ZData', pp(:,3));
    tipP(i,:) = c('D2');
    set(h.path, 'XData', tipP(1:i,1), 'YData', tipP(1:i,2), 'ZData', tipP(1:i,3));
    [~, ~, ks] = cycle_eval(ref, T(i));
    title(ax, sprintf('t = %5.2f s   %s   boom %3.0f bar   swing %3.0f bar   pin A1 %3.0f kN', T(i), ...
          strrep(ref.seg(ks).name, '_', ' '), abs(pr(i,1)), abs(pr(i,4)), FP(i,1)));
    drawnow;
    if make_video, writeVideo(vw, getframe(fig)); else, pause(fine*step/speed); end
end
if make_video, close(vw); fprintf('video written: lab21_cycle_3d.avi\n'); end

if exist('light_figures', 'file'), light_figures; end
