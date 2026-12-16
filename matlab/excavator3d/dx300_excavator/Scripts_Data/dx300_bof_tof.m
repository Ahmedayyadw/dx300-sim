%% DX300 BOF / TOF check (3D-1 step 1)
% Same as MathWorks Models/Overview/Excavator_Param_BOF_TOF.m (Design A only), but it reads the
% DX300 values from Excavator_Init_Params.m and Excavator_System_params.m. The Excavator Design app
% is NOT used: its edit fields hold the MathWorks masses/areas and overwrite these values.
% Run with the project open:  dx300_bof_tof
mdl_BOFTOF_setup = 'Excavator_Param_BOFTOF_Setup';
mdl_BOFTOF_calc  = 'Excavator_Param_BOFTOF_Calc';
Excavator_Init_Params
Excavator_System_params
if exist('reactivePr','var'), forceTestMaxReactiveCylPr = reactivePr; end   % diagnostic: holding-cylinder limit [bar]
fprintf('Active cyl limit %g bar, holding cyl limit %g bar\n', forceTestMaxActiveCylPr, forceTestMaxReactiveCylPr);
fprintf('Masses [kg]: boom %.0f, arm %.0f, bucket %.0f\n', LoadChart_BoomMass, LoadChart_StickMass, LoadChart_BucketMass);
Scenario = Excavator_Test_Scenario_Define;
if ~exist('pinSheet','var'), pinSheet = 'DX300 v3'; end
fprintf('Pin sheet: %s\n', pinSheet);
MPdata = readtable('Excavator_Pin_Locations_global.xlsx','Sheet',pinSheet,'Range','B2:F15','VariableNamingRule','preserve');
ExcvGlobal = Excavator_Pin_Locations_table2struct(MPdata);
ExcvLocal  = Excavator_Pin_Locations_global2local(ExcvGlobal);
res = struct();
for t = {'BOF','TOF'}
    Excavator_Test_Scenario_Select(t{1},mdl_BOFTOF_setup,mdl_BOFTOF_calc)
    simOut = sim(mdl_BOFTOF_calc);
    [fLoad,test_type,pBoom,pStick,pBucket,pinForces] = Excavator_simlogToBOFTOF(simOut.logsout);
    fprintf('%s = %.1f kN | p_boom %.1f, p_arm %.1f, p_bucket %.1f bar\n', test_type, fLoad, pBoom, pStick, pBucket);
    Excavator_BOFTOFLoad_plot(ExcvGlobal,fLoad,test_type,pBoom,pStick,pBucket,pinForces);
    res.(t{1}) = fLoad;
end
