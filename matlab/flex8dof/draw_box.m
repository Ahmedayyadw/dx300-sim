function draw_box(parent, xr, yr, zr, col, alpha)
% Axis-aligned box [xr] x [yr] x [zr] as one patch (for run_11_cycle_3d.m).
[X, Y, Z] = ndgrid(xr, yr, zr);  V = [X(:) Y(:) Z(:)];
F = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
patch('Parent', parent, 'Vertices', V, 'Faces', F, 'FaceColor', col, 'FaceAlpha', alpha, ...
      'EdgeColor', [0.2 0.2 0.2]);
end
