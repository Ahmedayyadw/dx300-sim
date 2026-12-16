% Controlled pump sizing sensitivity, retain native 1500 rpm command.
% Shop manual SP000068 and Kawasaki K5V140. Not a fitted regulator map.
mdl='Excavator_Complete';
Excavator_Init_Params
Excavator_System_params
Scenario=Excavator_Test_Scenario_Define;
Excavator_Test_Scenario_Select('loadedBucketDigCycle')
load_system(mdl);
pumpPRV.reliefPr=330*0.980665;
swingPRV.reliefPr=269.7;
maxPumpDisp=140;
tag='j1_displacement';
if exist('j1RatedSpeed','var') && j1RatedSpeed
    % SP002026 p.17 rated reference, ideal direct coupling sensitivity.
    tag='j1_rated';
    if exist('j1WorstCase','var') && j1WorstCase
        % Static equal sharing at full pump regulation pressure, ideal bound only.
        tag='j1_bound';
        maxPumpDisp=min(maxPumpDisp,300000*200*0.73549875/(1900*(pumpPRV.reliefPr+pumpPRV.regRange)));
        clear j1WorstCase
    end
    shaft=Simulink.ID.getHandle([mdl ':164']);
    filt=Simulink.ID.getHandle([mdl ':3054']);
    assert(strcmp(get_param(shaft,'constant_unit'),'rpm'));
    set_param(shaft,'constant','1900');
    set_param(filt,'Y0','1900','U0','1900');
    clear j1RatedSpeed
end
root=fullfile(currentProject().RootFolder,'..','..','..');
assert(~isfile(fullfile(root,'runs',[tag '.mat'])),'Use a fresh output checkout');
simOut=sim(mdl,'StopTime',num2str(stopTime),'SimMechanicsOpenEditorOnUpdate','off');
root=fullfile(currentProject().RootFolder,'..','..','..');
save(fullfile(root,'runs',[tag '.mat']),'simOut','-v7.3');
h=simOut.simlog_Excavator_Complete.Excavator.Hydraulics;
t=h.LeftPump.LeftPump.mechanical_power.series.time;
assert(t(end)>=stopTime-1e-6);
pw=zeros(size(t));
for j=1:2
    if j==1, pump=h.LeftPump.LeftPump; else, pump=h.RightPump.RightPump; end
    v=@(node,unit) reshape(node.series.values(unit),[],1);
    assert(isequal(t,pump.mechanical_power.series.time));
    pw=pw+v(pump.mechanical_power,'kW');
    dp(:,j)=v(pump.B.p,'bar')-v(pump.A.p,'bar');
    d(:,j)=v(pump.D,'cm^3/rev');
    flow(:,j)=-v(pump.q_B,'l/min');
    speed(:,j)=v(pump.omega,'rpm');
end
assert(all(isfinite([t pw dp d flow speed]),'all'));
raw=array2table([t pw dp d flow speed],'VariableNames',{'t_s','shaft_kW','left_bar','right_bar',...
    'left_cc_rev','right_cc_rev','left_L_min','right_L_min','left_rpm','right_rpm'});
writetable(raw,fullfile(root,'runs',[tag '.csv']));
rated=200*0.73549875;
r=table(maxPumpDisp,max(abs(speed),[],'all'),max(abs(d),[],'all'),max(abs(flow),[],'all'),...
    max(dp,[],'all'),max(pw),trapz(t,pw),trapz(t,max(pw-rated,0)),trapz(t,double(pw>rated)),...
    'VariableNames',{'limit_cc_rev','rpm','peak_cc_rev','peak_L_min','peak_dp_bar',...
    'peak_kW','net_kJ','excess_kJ','above_reference_s'});
disp(r)
writetable(r,fullfile(root,'rl',[tag '.csv']));
assert(r.peak_cc_rev<=maxPumpDisp+1e-6,'Displacement limit ineffective')
