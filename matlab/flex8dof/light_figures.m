function light_figures()
% Light theme for every open figure (MATLAB R2025a+ dark mode otherwise mixes dark axes with grey text).
% Safe in older MATLAB and Octave: does nothing there.
if exist('theme', 'file') || exist('theme', 'builtin')
    figs = findall(0, 'Type', 'figure');
    for k = 1:numel(figs)
        try, theme(figs(k), 'light'); catch, end
    end
end
end
