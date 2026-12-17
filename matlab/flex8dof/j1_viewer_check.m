function j1_viewer_check
% Record the actual viewer coordinates without exporting or overwriting images.
set(groot,'defaultFigureVisible','off')
[f,xyz]=j1_playback(false,true);
r=readtable('rl/j1_virtual.csv');
assert(isequal(size(xyz),[12 3 height(r)]) && all(isfinite(xyz),'all'))
file='runs/j1_viewer_nodes.csv';
assert(~isfile(file))
writematrix([r.t_s reshape(permute(xyz,[3 2 1]),height(r),[])],file)
close(f)
end
