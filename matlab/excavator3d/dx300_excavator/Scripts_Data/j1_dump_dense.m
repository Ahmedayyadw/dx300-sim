% Keep original position knots. Test cubic reconstruction versus linear holds.
assert(exist('stageMs','var') && ismember(stageMs,[5 2.5]))
baseText=string(fileread(which('j1_attached')));
assert(count(baseText,"simOut=sim(")==1)
eval(char(extractBefore(baseText,"simOut=sim(")))
assert(numel(converters)==4 && abs(str2double(get_param(mdl,'MaxStep'))-.0005)<eps)
for k=1:numel(converters)
    assert(str2double(get_param(converters{k},'InputFilterTimeConstant'))==.005)
    set_param(converters{k},'InputFilterTimeConstant',num2str(stageMs/1000));
end
knots=C.t(2:end-1);
assert(all(abs(diff(knots)-.01)<1e-9))
dense=linspace(knots(1),knots(end),10*(numel(knots)-1)+1)';
assert(max(abs(dense(1:10:end)-knots))<1e-10)
signals={'swingAng','boomPos','stickPos','bucketPos'};
values=[C.swing_deg C.boom_ext_mm C.stick_ext_mm C.bucket_ext_mm];
activeTestPos=Simulink.SimulationData.Dataset;
for k=1:4
    y=interp1(knots,values(2:end-1,k),dense,'spline');
    assert(max(abs(y(1:10:end)-values(2:end-1,k)))<1e-8)
    ts=timeseries([values(1,k);y;values(end,k)],[C.t(1);dense;C.t(end)]);
    activeTestPos=addElement(activeTestPos,ts,signals{k});
end
logName=sprintf('j1_dump_dense%d_motion',round(10*stageMs));
assert(~isfile(fullfile(currentProject().RootFolder,'..','..','..','rl',[logName '.csv'])))
fprintf('Cubic reconstruction with 1 ms spacing, stage %.1f ms, step %s s\n',stageMs,get_param(mdl,'MaxStep'))
simOut=sim(mdl,'StopTime',num2str(C.t(end)),'SimMechanicsOpenEditorOnUpdate','off');
dx300_export_motion_log
