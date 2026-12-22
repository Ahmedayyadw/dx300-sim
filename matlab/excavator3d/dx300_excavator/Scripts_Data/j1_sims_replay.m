%% J1 cross-check: replay a trace (tools/j1_sims.py export) in Excavator_Motion. Nothing is saved to the .slx.
% Same setup as dx300_review_motion (timingCase 'halfstep') plus the six-component wrench of j1_inertia_motion,
% with configurable file names. Set before running (all optional, absolute paths):
%   cmdCsv    commands.csv   t, swing_deg, boom_ext_mm, stick_ext_mm, bucket_ext_mm
%   wrenchCsv wrench.csv     t (includes the 1 s lead-in), Fx, Fy, Fz [kN], Tx, Ty, Tz [kN m]
%   logName   output CSV, relative to <repo>/rl without the extension (dx300_export_motion_log)
% Run in a fresh MATLAB session with the project open.
maxNumCompThreads(2);
root = fullfile(currentProject().RootFolder, '..', '..', '..');
if ~exist('cmdCsv','var'),    cmdCsv    = fullfile(root, 'runs', 'sims', 'commands.csv'); end
if ~exist('wrenchCsv','var'), wrenchCsv = fullfile(root, 'runs', 'sims', 'wrench.csv'); end
if ~exist('logName','var'),   logName   = '../runs/sims/sim_log'; end
C = readtable(cmdCsv);
W = readtable(wrenchCsv);
settle = 1;                                     % stationary lead-in, must equal SETTLE_S in tools/j1_sims.py
assert(all(diff(C.t)>0) && C.t(1)==0 && abs(W.t(1)-settle)<1e-8 && abs(W.t(end)-C.t(end)-settle)<1e-8, ...
    'Commands and wrench do not share one time grid');

dx300_set_pins
dx300_lock_base
Excavator_Init_Params
Excavator_System_params
ExcvGlobal = Excavator_Pin_Locations_global('DX300 v3');
ExcvLocal = Excavator_Pin_Locations_global2local(ExcvGlobal);
Scenario = Excavator_Test_Scenario_Define;
Excavator_Test_Scenario_Select('loadedBucketDigCycle')
bucketLoadsActive = 0;

C.t = C.t + settle;
C = [C(1,:); C; C(end,:)];
C.t(1) = 0;
C.t(end) = C.t(end) + 0.1;
activeTestPos = Simulink.SimulationData.Dataset;
activeTestPos = addElement(activeTestPos, timeseries(C.swing_deg,C.t), 'swingAng');
activeTestPos = addElement(activeTestPos, timeseries(C.boom_ext_mm,C.t), 'boomPos');
activeTestPos = addElement(activeTestPos, timeseries(C.stick_ext_mm,C.t), 'stickPos');
activeTestPos = addElement(activeTestPos, timeseries(C.bucket_ext_mm,C.t), 'bucketPos');

% Assembly seed: drawing-relative start angles (first command pose = Lab 24 dig start) and the passive right slide
d = ExcvGlobal.Boom.ToStick - ExcvGlobal.Chassis.ToBoom;
initChassisToBoomRevPos = -5 - atan2d(d(2),d(1));
initBoomToStickRevPos = -60 - (-74.49);
initStickToBucketRevPos = 0 - (-16.92);
if exist('startDeg','var')                      % [boom arm bucket] of the first trace sample, if not the Lab 24 start
    initChassisToBoomRevPos = startDeg(1) - atan2d(d(2),d(1));
    initBoomToStickRevPos = startDeg(2) - (-74.49);
    initStickToBucketRevPos = startDeg(3) - (-16.92);
end
initBoomPistonPos = C.boom_ext_mm(1);
initStickPistonPos = C.stick_ext_mm(1);
initBucketPistonPos = C.bucket_ext_mm(1);
mdl = 'Excavator_Motion';
ff = @(n) find_system(mdl,'LookUnderMasks','all','FollowLinks','on','MatchFilter',@Simulink.match.allVariants,'Name',n);
right = ff('RightBoomCylToRightBoomPiston');
right = right(cellfun(@(b) isfield(get_param(b,'ObjectParameters'),'PzPositionTargetSpecify'), right));
assert(isscalar(right),'Expected one right boom slide');
set_param(right{1},'PzPositionTargetSpecify','on','PzPositionTargetPriority','High', ...
    'PzPositionTargetValue','initBoomPistonPos','PzPositionTargetValueUnits','mm');
converters = strcat(sprintf('%s/Simulink-PS\nConverter',mdl),{'','1','2','3'});
for idx = 1:numel(converters)
    assert(str2double(get_param(converters{idx},'InputFilterTimeConstant'))==0.05, 'Unexpected baseline filter');
    set_param(converters{idx},'InputFilterTimeConstant','0.005');
end
assert(strcmp(get_param(mdl,'SolverType'),'Variable-step'),'Expected variable-step solver');
set_param(mdl,'MaxStep','0.0005');

% Wrench at the bucket CoM. dx300_soil_inject adds Fy, Fz, Tx; the other three are added here.
dx300_soil_inject
soilFy = timeseries([0;W.Fy],[0;W.t]); soilFz = timeseries([0;W.Fz],[0;W.t]); soilTx = timeseries([0;W.Tx],[0;W.t]);
soilFx = timeseries([0;W.Fx],[0;W.t]); soilTy = timeseries([0;W.Ty],[0;W.t]); soilTz = timeseries([0;W.Tz],[0;W.t]);
for inputName = ["soilFyWS","soilFzWS","soilTxWS"]
    block = ff(char(inputName));
    assert(isscalar(block));
    set_param(block{1},'Interpolate','off');    % held, as the recorded comparison
end
bf = ff('BucketForces'); bf = bf{1}; sys = get_param(bf,'Parent');
for pair = {"ForceX","TorqueY","TorqueZ"}
    suffix = char(pair{1}); short = [suffix(1) lower(suffix(end))];
    ws = ['soil' short 'WS']; ps = ['PS_' short];
    set_param(bf,['Enable' suffix],'on');
    add_block([sys '/soilTxWS'],[sys '/' ws],'VariableName',['soil' short]);
    add_block([sys '/PS_Tx'],[sys '/' ps]);
    if strcmp(short,'Fx'), set_param([sys '/' ps],'Unit','kN'); end
    add_line(sys,[ws '/1'],[ps '/1']);
    ph = get_param(bf,'PortHandles'); ports = [ph.LConn ph.RConn];
    openPort = ports(arrayfun(@(h) get_param(h,'Line')==-1,ports));
    assert(isscalar(openPort));
    ph = get_param([sys '/' ps],'PortHandles');
    add_line(sys,ph.RConn(1),openPort(1));
end

simOut = sim(mdl,'StopTime',num2str(C.t(end)),'SimMechanicsOpenEditorOnUpdate','off');
dx300_export_motion_log
assert(abs(mod(T.boom_roll(1)-initChassisToBoomRevPos+180,360)-180)<1, 'Wrong boom assembly. Reject force comparison.');
