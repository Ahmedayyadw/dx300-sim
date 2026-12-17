% Controlled feasibility test on the existing complete model's own scenario.
mdl='Excavator_Complete';
Excavator_Init_Params
Excavator_System_params
Scenario=Excavator_Test_Scenario_Define;
Excavator_Test_Scenario_Select('loadedBucketDigCycle')
load_system(mdl);
pumpPRV.reliefPr=330*0.980665;
swingPRV.reliefPr=269.7;
fprintf('Configured pump %g swing %g function %g bar, duration %g s\n',...
    pumpPRV.reliefPr,swingPRV.reliefPr,fcnPRV.reliefPr,stopTime);
simOut=sim(mdl,'StopTime',num2str(stopTime),'SimMechanicsOpenEditorOnUpdate','off');
root=fullfile(currentProject().RootFolder,'..','..','..');
save(fullfile(root,'runs','j1_fluids_backup.mat'),'simOut','-v7.3');
press=simOut.logsout_Excavator_Complete.get('PressureSensors').Values;
names={'BoomHEPr','BoomREPr','StickHEPr','StickREPr','BucketHEPr','BucketREPr','SwingASidePr','SwingBSidePr'};
result=table(pumpPRV.reliefPr,swingPRV.reliefPr,fcnPRV.reliefPr,stopTime,...
    'VariableNames',{'pump_setting_bar','swing_setting_bar','function_setting_bar','duration_s'});
for jj=1:numel(names)
    ts=press.(names{jj});
    assert(all(isfinite(ts.Data(:))) && ts.Time(end)>=stopTime-1e-6);
    result.([names{jj} '_max_bar'])=max(ts.Data(:));
end
out=fullfile(root,'rl','j1_fluids.csv');
writetable(result,out);
hyd=simOut.simlog_Excavator_Complete.Excavator.Hydraulics;
L=hyd.LeftPump.LeftPump.mechanical_power.series;
R=hyd.RightPump.RightPump.mechanical_power.series;
assert(isequal(L.time,R.time));
pw=L.values('kW')+R.values('kW');
result.shaft_net_kJ=trapz(L.time,pw);
result.shaft_peak_kW=max(pw);
writetable(result,out);
disp(result)
