%% DX300 dig cycle in 3D (3D-a): MathWorks Excavator_Motion with the DX300 pins
% Prescribed cylinder extensions + swing -> required cylinder forces / swing torque, soil load on.
% Needs Simscape + Multibody only (no Simscape Fluids). Run with the project open:  dx300_motion_cycle
% Uses the MathWorks loadedBucketDigCycle motion (cylinder extensions in mm, swing in deg).
mdl = 'Excavator_Motion';
if ~exist('pinSheet','var'), pinSheet = 'DX300 v3'; end
Excavator_Init_Params
Excavator_System_params
ExcvGlobal = Excavator_Pin_Locations_global(pinSheet);
ExcvLocal  = Excavator_Pin_Locations_global2local(ExcvGlobal);
fprintf('Pin sheet: %s | masses boom %.0f, arm %.0f, bucket %.0f kg\n', pinSheet, ...
    LoadChart_BoomMass, LoadChart_StickMass, LoadChart_BucketMass);
load ScenarioMotion
activeScenario = 'loadedBucketDigCycle';
Excavator_Test_Scenario_Select(activeScenario)
activeTestPos = ScenarioMotion.(activeScenario);
simOut = sim(mdl);
Excavator_Motion_plot2position
Excavator_Motion_plot3forces
Excavator_Motion_plot4loadsoil
disp('Done: the 3D animation is in Mechanics Explorer; force plots are in the figure windows.')
