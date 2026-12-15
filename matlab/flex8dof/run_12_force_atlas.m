%% Force atlas of the DX300 front attachment - all design checks in one go
% Runs, in order (about 2-3 min in MATLAB; Octave is much slower):
%   run_10_cycle          Lab 21 working cycle, forces at every instant         (needed by 12a, 12b)
%   run_12a_fbd           DC1 free-body diagrams of boom, arm, bucket (rest + worst instant)
%   run_12b_decomposition DC2 each force split into gravity / inertia / centrifugal+Coriolis
%   run_12c_load_cases    DC3 design load cases LC1-LC9 (digging forces vs DX300 sheets, digging pin
%                         loads, lift capacity, workspace map, payload, swing, relief envelope, sensitivity)
%   run_12d_speed         DC4 the cycle at 0.5x, 1x, 1.5x speed
% Every script can also be run on its own. Results and limits: README.md, "Force atlas".
do_plots = true;
run_10_cycle;
run_12a_fbd;
run_12b_decomposition;
run_12c_load_cases;
run_12d_speed;
