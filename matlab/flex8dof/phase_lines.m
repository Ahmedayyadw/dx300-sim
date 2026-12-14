function phase_lines(tb, nm)
% phase boundaries (vertical lines) and names, works in MATLAB and Octave
yl = ylim;  hold on;
for i = 1:numel(tb)
    plot([tb(i) tb(i)], yl, ':', 'Color', [0.6 0.6 0.6], 'HandleVisibility', 'off');
    if ~isempty(nm), text(tb(i) + 0.2, yl(2), nm{i}, 'VerticalAlignment', 'top', 'FontSize', 8, 'HandleVisibility', 'off'); end
end
ylim(yl);
end
