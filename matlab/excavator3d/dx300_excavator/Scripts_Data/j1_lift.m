% 3D-1 assembly test only, default Lift pose. Does not determine tipping.
root=fullfile(currentProject().RootFolder,'..','..','..');
Excavator_Init_Params
Excavator_System_params
Scenario=Excavator_Test_Scenario_Define;
MPdata=readtable('Excavator_Pin_Locations_global.xlsx','Sheet','DX300 v3',...
    'Range','B2:F15','VariableNamingRule','preserve');
ExcvGlobal=Excavator_Pin_Locations_table2struct(MPdata);
ExcvLocal=Excavator_Pin_Locations_global2local(ExcvGlobal);
Excavator_Test_Scenario_Select('Lift')
simOut=sim('Excavator_Param_BOFTOF_Calc');
[load_kN,kind,boom_bar,stick_bar,bucket_bar,pins]=Excavator_simlogToBOFTOF(simOut.logsout);
assert(strcmp(kind,'Load') && all(isfinite([load_kN boom_bar stick_bar bucket_bar])));
T=table(load_kN,boom_bar,stick_bar,bucket_bar,forceTestMaxActiveCylPr,forceTestMaxReactiveCylPr);
writetable([T struct2table(pins)],fullfile(root,'rl','j1_lift.csv'));
disp(T)
