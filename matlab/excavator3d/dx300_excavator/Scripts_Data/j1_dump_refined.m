% Repeat only the 2.5 ms dense command case with half the solver maximum step.
stageMs=2.5;
denseText=string(fileread(which('j1_dump_dense')));
assert(count(denseText,"logName=sprintf")==1)
eval(char(extractBefore(denseText,"logName=sprintf")))
logName='j1_dump_refined_motion';
assert(~isfile(fullfile(currentProject().RootFolder,'..','..','..','rl',[logName '.csv'])))
set_param(mdl,'MaxStep','0.00025')
fprintf('Dense solver sensitivity %s max %s s\n',get_param(mdl,'Solver'),get_param(mdl,'MaxStep'))
simOut=sim(mdl,'StopTime',num2str(C.t(end)),'SimMechanicsOpenEditorOnUpdate','off');
dx300_export_motion_log
