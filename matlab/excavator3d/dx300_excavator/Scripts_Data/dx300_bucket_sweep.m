%% 3D-4 diagnostic: hold boom + arm still, step only the bucket cylinder; static forces + bucket frame angle
% Run after dx300_set_pins.  Reads rl/3d4_bucket_sweep_python.csv, writes rl/3d4_bucket_sweep_simscape.csv
root = fullfile(currentProject().RootFolder, '..', '..', '..');
B = readtable(fullfile(root, 'rl', '3d4_bucket_sweep_python.csv'));
mdl = 'Excavator_Motion';
Excavator_Init_Params; Excavator_System_params
Scenario = Excavator_Test_Scenario_Define; Excavator_Test_Scenario_Select('loadedBucketDigCycle'); bucketLoadsActive = 0;
out3 = zeros(height(B), 5);
for n = 1:height(B)
    T = [0; 2];
    activeTestPos = Simulink.SimulationData.Dataset;
    activeTestPos = addElement(activeTestPos, timeseries([0; 0], T), 'swingAng');
    activeTestPos = addElement(activeTestPos, timeseries(B.boom_ext_mm([n n]),   T), 'boomPos');
    activeTestPos = addElement(activeTestPos, timeseries(B.stick_ext_mm([n n]),  T), 'stickPos');
    activeTestPos = addElement(activeTestPos, timeseries(B.bucket_ext_mm([n n]), T), 'bucketPos');
    o = sim(mdl, 'StopTime', '2');
    F = o.logsout_Excavator_Motion.get('ActuatorFrc').Values; K = o.logsout_Excavator_Motion.get('FramePosOri').Values;
    yb = reshape(K.Boom.ypr.Data, 3, []); yk = reshape(K.Bucket.ypr.Data, 3, []);
    out3(n,1:3) = [2*double(F.BoomFrc.Data(end)), double(F.StickFrc.Data(end)), double(F.BucketFrc.Data(end))]/1e3;
    out3(n,4:5) = [yb(3,end), yk(3,end)];
    fprintf('q4 %4d: sim boom %7.1f arm %7.1f bucket %7.1f kN | python %7.1f %7.1f %7.1f | roll boom %7.1f bucket %7.1f\n', ...
        B.q4_deg(n), out3(n,1:3), B.py_boom_kN(n), B.py_arm_kN(n), B.py_bucket_kN(n), out3(n,4:5));
end
writematrix([B.q4_deg out3], fullfile(root, 'rl', '3d4_bucket_sweep_simscape.csv'));
