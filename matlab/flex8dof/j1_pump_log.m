function j1_pump_log
% Port energy audit of the retained complete scenario. No model changes.
load('runs/j1_fluids_backup.mat','simOut');
h=simOut.simlog_Excavator_Complete.Excavator.Hydraulics;
t=h.LeftPump.LeftPump.mechanical_power.series.time;
out=zeros(numel(t),2);
rows=[];
for j=1:2
    if j==1, pump=h.LeftPump.LeftPump; else, pump=h.RightPump.RightPump; end
    v=@(node,unit) reshape(node.series.values(unit),[],1);
    assert(isequal(t,pump.mechanical_power.series.time));
    mech=v(pump.mechanical_power,'kW');
    hyd=v(pump.hydraulic_power,'kW');
    pa=v(pump.A.p,'bar'); pb=v(pump.B.p,'bar');
    qa=v(pump.q_A,'l/min'); qb=v(pump.q_B,'l/min');
    hp=-(pa.*qa+pb.*qb)/600;
    rpm=v(pump.omega,'rpm'); dispcc=v(pump.D,'cm^3/rev');
    rhoA=v(pump.rho_A,'kg/m^3'); rhoB=v(pump.rho_B,'kg/m^3');
    imbalance=(qa.*rhoA+qb.*rhoB)/60000;
    leak=v(pump.mdot_leakage,'kg/s');
    assert(all(isfinite([mech hyd hp imbalance leak]),'all'));
    trace(:,j)=pb-pa; %#ok<AGROW>
    out=out+[mech hp];
    rows(j,:)=[j max(abs(rpm)) max(abs(dispcc)) max(abs(qb)) ...
        max(abs(pb-pa)) trapz(t,mech) trapz(t,hyd) trapz(t,hp) ...
        trapz(t,double(abs(pb-pa)>323.61945)) ...
        max(abs(imbalance)) max(abs(leak)) max(abs(rhoB-rhoA))]; %#ok<AGROW>
end
a=array2table(rows,'VariableNames',{'pump','rpm','peak_cc_rev','peak_B_Lmin',...
    'peak_dp_bar','shaft_kJ','logged_hyd_kJ','exported_pQ_kJ','above_setting_s',...
    'peak_mass_error_kg_s','peak_leak_kg_s','peak_density_difference_kg_m3'});
disp(a)
writetable(a,'rl/j1_pump.csv');
fprintf('Time %.5f to %.5f, shaft energy above rated power envelope %.3f kJ\n',...
    t(1),t(end),trapz(t,max(out(:,1)-200*0.73549875,0)));
disp(simOut.SimulationMetadata.ModelInfo.SolverInfo)
% Preserve the native, nonuniform solver grid for plotting.
raw=array2table([t trace out],'VariableNames',{'t_s','left_bar','right_bar','shaft_kW','ports_kW'});
writetable(raw,'runs/j1_pump_trace.csv');
end
