%% 3D-4 diagnostic: hold the DX300 model still at poses of the Python cycle -> pure static cylinder forces
% Run after dx300_set_pins (model workspace holds the DX300 pins/masses).  Prints boom (x2), arm, bucket forces.
if ~exist('cycleTag','var'), cycleTag = 'py_nopayload_dx300geom'; end
root = fullfile(currentProject().RootFolder, '..', '..', '..');
C = readtable(fullfile(root, 'rl', ['3d4_cycle_' cycleTag '.csv']));
mdl = 'Excavator_Motion';
Excavator_Init_Params; Excavator_System_params
Scenario = Excavator_Test_Scenario_Define; Excavator_Test_Scenario_Select('loadedBucketDigCycle'); bucketLoadsActive = 0;
tt = [2.0 5.0 9.0 13.5 17.9]; res = zeros(numel(tt), 3);
for n = 1:numel(tt)
    [~, i] = min(abs(C.t - tt(n))); T = [0; 2];
    activeTestPos = Simulink.SimulationData.Dataset;
    activeTestPos = addElement(activeTestPos, timeseries([0; 0], T), 'swingAng');   % no swing: pure gravity
    activeTestPos = addElement(activeTestPos, timeseries(C.boom_ext_mm([i i]),   T), 'boomPos');
    activeTestPos = addElement(activeTestPos, timeseries(C.stick_ext_mm([i i]),  T), 'stickPos');
    activeTestPos = addElement(activeTestPos, timeseries(C.bucket_ext_mm([i i]), T), 'bucketPos');
    out = sim(mdl, 'StopTime', '2');
    F = out.logsout_Excavator_Motion.get('ActuatorFrc').Values;
    last = @(ts) double(ts.Data(end));
    res(n,:) = [2*last(F.BoomFrc), last(F.StickFrc), last(F.BucketFrc)]/1e3;
    fprintf('t = %4.1f s pose: boom(x2) %8.1f kN | arm %8.1f kN | bucket %8.1f kN\n', tt(n), res(n,:));
end
writematrix([tt(:) res], fullfile(root, 'rl', '3d4_static_check_simscape.csv'));
