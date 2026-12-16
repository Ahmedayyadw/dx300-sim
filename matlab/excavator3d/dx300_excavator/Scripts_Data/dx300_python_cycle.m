%% 3D-4: drive the Simscape DX300 (Excavator_Motion) with a Python 8-DOF cycle
% Input:  rl/3d4_cycle_<cycleTag>.csv  (from tools/export_cycle_to_simscape.py)
% Output: rl/3d4_simscape_<cycleTag>.csv (Simscape cylinder forces + frames) for the comparison in Python.
% Soil load OFF (bucketLoadsActive = 0): compare the no-soil cycle first.  Run:  cycleTag = 'none'; dx300_python_cycle
if ~exist('cycleTag','var'), cycleTag = 'none'; end
root = fullfile(currentProject().RootFolder, '..', '..', '..');
C = readtable(fullfile(root, 'rl', ['3d4_cycle_' cycleTag '.csv']));
mdl = 'Excavator_Motion';
Excavator_Init_Params
Excavator_System_params
pinSheet = 'DX300 v3';
ExcvGlobal = Excavator_Pin_Locations_global(pinSheet);
ExcvLocal  = Excavator_Pin_Locations_global2local(ExcvGlobal);
Scenario = Excavator_Test_Scenario_Define;
Excavator_Test_Scenario_Select('loadedBucketDigCycle')   % sets the remaining scenario variables
bucketLoadsActive = 0;                                   % no MathWorks soil load
activeTestPos = Simulink.SimulationData.Dataset;
activeTestPos = addElement(activeTestPos, timeseries(C.swing_deg,     C.t), 'swingAng');
activeTestPos = addElement(activeTestPos, timeseries(C.boom_ext_mm,   C.t), 'boomPos');
activeTestPos = addElement(activeTestPos, timeseries(C.stick_ext_mm,  C.t), 'stickPos');
activeTestPos = addElement(activeTestPos, timeseries(C.bucket_ext_mm, C.t), 'bucketPos');
fprintf('Python cycle %s: %.1f s, pins %s, soil off\n', cycleTag, C.t(end), pinSheet);
simOut = sim(mdl, 'StopTime', num2str(C.t(end)));
Excavator_Motion_plot2position
Excavator_Motion_plot3forces
logName = ['3d4_simscape_' cycleTag];
dx300_export_motion_log
