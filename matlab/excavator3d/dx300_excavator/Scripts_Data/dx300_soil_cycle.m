%% 3D-3: DX300 dig phase with the Python soil load in Simscape (base locked, DX300 pins/masses)
% Input rl/3d4_cycle_<cycleTag>.csv (tools/export_cycle_to_simscape.py <tag> --dx300), output rl/3d4_simscape_<cycleTag>.csv
if ~exist('cycleTag','var'), cycleTag = 'sand_stiffdig_dx300geom'; end
if ~exist('tEnd','var'), tEnd = 3.8; end                       % dig phase of the Lab 24/25 cycle
root = fullfile(currentProject().RootFolder, '..', '..', '..');
C = readtable(fullfile(root, 'rl', ['3d4_cycle_' cycleTag '.csv']));
mdl = 'Excavator_Motion';
Excavator_Init_Params; Excavator_System_params
Scenario = Excavator_Test_Scenario_Define; Excavator_Test_Scenario_Select('loadedBucketDigCycle'); bucketLoadsActive = 0;
dx300_set_pins; dx300_lock_base; dx300_soil_inject
soilFy = timeseries(C.soil_Fy_kN, C.t); soilFz = timeseries(C.soil_Fz_kN, C.t); soilTx = timeseries(C.soil_Tx_kNm, C.t);
activeTestPos = Simulink.SimulationData.Dataset;
activeTestPos = addElement(activeTestPos, timeseries(C.swing_deg,     C.t), 'swingAng');
activeTestPos = addElement(activeTestPos, timeseries(C.boom_ext_mm,   C.t), 'boomPos');
activeTestPos = addElement(activeTestPos, timeseries(C.stick_ext_mm,  C.t), 'stickPos');
activeTestPos = addElement(activeTestPos, timeseries(C.bucket_ext_mm, C.t), 'bucketPos');
fprintf('Soil cycle %s: 0..%.1f s, peak soil |F| %.1f kN, |T| %.1f kN m\n', cycleTag, tEnd, max(hypot(C.soil_Fy_kN, C.soil_Fz_kN)), max(abs(C.soil_Tx_kNm)));
simOut = sim(mdl, 'StopTime', num2str(tEnd));
Excavator_Motion_plot3forces
logName = ['3d4_simscape_' cycleTag]; dx300_export_motion_log
