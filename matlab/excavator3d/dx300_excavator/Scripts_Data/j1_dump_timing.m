% Paired 3D-4 fixed-load diagnostic. Same CAD and stamps. No preview.
% Use same 0.5 ms solver maximum as j1_attached to isolate converter lag.
baseText=string(fileread(which('j1_attached')));
assert(count(baseText,"simOut=sim(")==1)
eval(char(extractBefore(baseText,"simOut=sim(")))
assert(numel(converters)==4 && abs(str2double(get_param(mdl,'MaxStep'))-.0005)<eps)
for k=1:numel(converters)
    assert(str2double(get_param(converters{k},'InputFilterTimeConstant'))==.005)
    set_param(converters{k},'InputFilterTimeConstant','0.0025');
end
logName='j1_dump_fast_motion';
assert(~isfile(fullfile(currentProject().RootFolder,'..','..','..','rl',[logName '.csv'])))
simOut=sim(mdl,'StopTime',num2str(C.t(end)),'SimMechanicsOpenEditorOnUpdate','off');
dx300_export_motion_log
