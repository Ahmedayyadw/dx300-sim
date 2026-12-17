% Separate in-memory loaded replay using the exact seeded setup and command grid.
root=fullfile(currentProject().RootFolder,'..','..','..');
C=readtable(fullfile(root,'rl','3d4_cycle_sand_stiffdig_dx300geom.csv'));
W=readtable(fullfile(root,'runs','j1_sand.csv'));
assert(all(diff(C.t)>0) && abs(W.t(end)-C.t(end)-1)<1e-8);
previewReplay=false; timingCase='halfstep';
scriptText=fileread(which('dx300_review_motion'));
scriptText=extractAfter(string(scriptText),"zero swing');");
assert(contains(scriptText,"dx300_set_pins"));
eval(char(extractBefore(scriptText,"simOut = sim(")));
dx300_soil_inject
soilFy=timeseries([0;W.Fy],[0;W.t]);
soilFz=timeseries([0;W.Fz],[0;W.t]);
soilTx=timeseries([0;W.Tx],[0;W.t]);
for inputName = ["soilFyWS","soilFzWS","soilTxWS"]
    block=ff(char(inputName));
    assert(isscalar(block));
    set_param(block{1},'Interpolate','off');
end
simOut=sim(mdl,'StopTime',num2str(C.t(end)),'SimMechanicsOpenEditorOnUpdate','off');
logName='j1_sand_motion';
dx300_export_motion_log
assert(abs(mod(T.boom_roll(1)-initChassisToBoomRevPos+180,360)-180)<1);
