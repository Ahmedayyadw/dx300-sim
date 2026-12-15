function sgtitle_compat(s)
% Figure title above subplots: sgtitle in MATLAB, a text annotation in Octave.
if exist('sgtitle', 'file') || exist('sgtitle', 'builtin'), sgtitle(s);
else, annotation('textbox', [0 0.94 1 0.06], 'String', s, 'EdgeColor', 'none', 'HorizontalAlignment', 'center');
end
end
