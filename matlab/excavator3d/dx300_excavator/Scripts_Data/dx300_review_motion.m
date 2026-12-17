%% 3D-4 fixed-base, no soil, no payload, no swing. Fresh project session only.
% Use the existing DX300 v3 model and solve for the near-design assembly.
% See docs/moving_arm.md. Changes stay in memory. No SLX is saved.
root = fullfile(currentProject().RootFolder, '..', '..', '..');
C = readtable(fullfile(root, 'rl', '3d4_cycle_py_nopayload_noswing_dx300geom.csv'));
assert(all(diff(C.t)>0) && all(C.swing_deg==0), 'Expected increasing time and zero swing');
dx300_set_pins
dx300_lock_base
Excavator_Init_Params
Excavator_System_params
ExcvGlobal = Excavator_Pin_Locations_global('DX300 v3');
ExcvLocal = Excavator_Pin_Locations_global2local(ExcvGlobal);
Scenario = Excavator_Test_Scenario_Define;
Excavator_Test_Scenario_Select('loadedBucketDigCycle')
bucketLoadsActive = 0;
% Optional offline diagnostic. Compare the full trajectory from t=1 s.
% Two 50 ms filter stages have 100 ms group delay at low frequency.
if ~exist('previewReplay','var'), previewReplay = false; end
if ~exist('timingCase','var'), timingCase = 'default'; end
assert(ismember(string(timingCase),["default","hold","fast","refined","halfstep"]), 'Unknown timing case');
assert(~previewReplay || strcmp(timingCase,'default'), 'Timing cases forbid preview');
if previewReplay || ~strcmp(timingCase,'default')
    settle = 1;
    preview = double(previewReplay)*2*0.05;
    C.t = C.t + settle - preview;
    C = [C(1,:); C; C(end,:)];
    C.t(1) = 0;
    C.t(end) = C.t(end) + preview + 0.1;
end
activeTestPos = Simulink.SimulationData.Dataset;
activeTestPos = addElement(activeTestPos, timeseries(C.swing_deg,C.t), 'swingAng');
activeTestPos = addElement(activeTestPos, timeseries(C.boom_ext_mm,C.t), 'boomPos');
activeTestPos = addElement(activeTestPos, timeseries(C.stick_ext_mm,C.t), 'stickPos');
activeTestPos = addElement(activeTestPos, timeseries(C.bucket_ext_mm,C.t), 'bucketPos');

% Initial Lab 24 angles relative to the assembly drawing. The passive right
% slide must start on the same side of the cylinder base as the driven left.
d = ExcvGlobal.Boom.ToStick - ExcvGlobal.Chassis.ToBoom;
initChassisToBoomRevPos = -5 - atan2d(d(2),d(1));
initBoomToStickRevPos = -60 - (-74.49);
initStickToBucketRevPos = 0 - (-16.92);
initBoomPistonPos = C.boom_ext_mm(1);
initStickPistonPos = C.stick_ext_mm(1);
initBucketPistonPos = C.bucket_ext_mm(1);
mdl = 'Excavator_Motion';
right = find_system(mdl,'LookUnderMasks','all','FollowLinks','on', ...
    'MatchFilter',@Simulink.match.allVariants,'Name','RightBoomCylToRightBoomPiston');
right = right(cellfun(@(b) isfield(get_param(b,'ObjectParameters'),'PzPositionTargetSpecify'), right));
assert(isscalar(right),'Expected one right boom slide');
set_param(right{1},'PzPositionTargetSpecify','on','PzPositionTargetPriority','High', ...
    'PzPositionTargetValue','initBoomPistonPos','PzPositionTargetValueUnits','mm');
fprintf('3D-4 target boom roll %.4f deg, right slide %.3f mm\n', ...
    initChassisToBoomRevPos,initBoomPistonPos);
% Same stamped motion after a stationary lead-in. Fast and step checks use the shorter filter.
if ~strcmp(timingCase,'default')
    converters = strcat(sprintf('%s/Simulink-PS\nConverter',mdl),{'','1','2','3'});
    for idx = 1:numel(converters)
        conv = converters{idx};
        assert(strcmp(get_param(conv,'FilteringAndDerivatives'),'filter') && ...
            strcmp(get_param(conv,'SimscapeFilterOrder'),'2') && ...
            str2double(get_param(conv,'InputFilterTimeConstant'))==0.05, ...
            'Unexpected baseline filter');
        if ismember(string(timingCase),["fast","refined","halfstep"])
            set_param(conv,'InputFilterTimeConstant','0.005');
        end
        fprintf('%s filter %s s\n',timingCase,get_param(conv,'InputFilterTimeConstant'));
    end
    assert(C.t(2)==1,'Timing case must start at 1 s');
end
% Probe resolution of the 5 ms stages without changing commands or output times.
if ismember(string(timingCase),["refined","halfstep"])
    assert(strcmp(get_param(mdl,'SolverType'),'Variable-step'),'Expected variable-step solver');
    step = 0.001 / (1 + strcmp(timingCase,'halfstep'));
    set_param(mdl,'MaxStep',num2str(step));
    fprintf('Refined maximum solver step %s s\n',get_param(mdl,'MaxStep'));
end
simOut = sim(mdl,'StopTime',num2str(C.t(end)),'SimMechanicsOpenEditorOnUpdate','off');
logName = '3d4_simscape_review_seeded';
if previewReplay, logName = '3d4_simscape_review_preview'; end
if ~strcmp(timingCase,'default'), logName = ['3d4_simscape_review_' timingCase]; end
dx300_export_motion_log
fprintf('Initial boom roll %.4f deg\n', T.boom_roll(1));
assert(abs(mod(T.boom_roll(1)-initChassisToBoomRevPos+180,360)-180)<1, ...
    'Wrong boom assembly. Reject force comparison.');
