function fbd_plot(ax, Lk, scale, ttl)
% Draw one link's free-body diagram: outline, force arrows (length = force/scale), labels in kN.
axes(ax); cla(ax); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on');
plot(ax, Lk.outline(:,1), Lk.outline(:,2), '-', 'Color', [0.35 0.35 0.35], 'LineWidth', 4);
cols = lines(numel(Lk.F));
for j = 1:numel(Lk.F)
    Fj = Lk.F(j);  n = norm(Fj.v);
    if n < 1, continue; end
    d = Fj.v/scale;
    st = '-';  if Fj.dashed, st = '--'; end
    quiver(ax, Fj.at(1), Fj.at(2), d(1), d(2), 0, st, 'Color', cols(j,:), 'LineWidth', 1.8, 'MaxHeadSize', 0.15);
    text(ax, Fj.at(1) + d(1)*1.05, Fj.at(2) + d(2)*1.05, sprintf(' %s %.0f kN', Fj.name, n/1e3), ...
         'FontSize', 8, 'Color', cols(j,:)*0.8);
end
plot(ax, Lk.outline(:,1), Lk.outline(:,2), 'ko', 'MarkerSize', 4, 'MarkerFaceColor', 'w');
pts = [Lk.outline; reshape([Lk.F.at], 2, [])'; reshape([Lk.F.at], 2, [])' + reshape([Lk.F.v], 2, [])'/scale];
pad = 0.15*max(range(pts));  xlim(ax, [min(pts(:,1)) - pad, max(pts(:,1)) + 3*pad]);
ylim(ax, [min(pts(:,2)) - pad, max(pts(:,2)) + pad]);
title(ax, sprintf('%s   (sum of forces: %.2f kN)', ttl, Lk.residual/1e3));
xlabel(ax, 'r from A1 [m]'); ylabel(ax, 'z from A1 [m]');
end
