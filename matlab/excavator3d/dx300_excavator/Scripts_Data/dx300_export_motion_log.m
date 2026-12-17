%% Export the last Excavator_Motion run (simOut) to CSV for the cylinder-extension calibration (3D-4)
% Run right after dx300_motion_cycle, with simOut still in the workspace:  dx300_export_motion_log
L  = simOut.logsout_Excavator_Motion;
P  = L.get('PosSensors').Values;  Fr = L.get('ActuatorFrc').Values;  FP = L.get('FramePosOri').Values;
t  = P.BoomPos.Time;
rs = @(ts) interp1(ts.Time, double(reshape(squeeze(ts.Data), numel(ts.Time), [])), t, 'linear', 'extrap');
ypr = @(s) interp1(s.ypr.Time, double(reshape(s.ypr.Data, 3, [])'), t, 'linear', 'extrap');
T = table(t, rs(P.BoomPos), rs(P.StickPos), rs(P.BucketPos), rs(P.SwingAng), ...
          rs(Fr.BoomFrc), rs(Fr.StickFrc), rs(Fr.BucketFrc), rs(Fr.SwingTrq), ...
          'VariableNames', {'t','boom_ext_m','stick_ext_m','bucket_ext_m','swing_rad', ...
                            'boom_F_N','stick_F_N','bucket_F_N','swing_T_Nm'});
B = rs(FP.Boom.xyz); K = rs(FP.Bucket.xyz); Yb = ypr(FP.Boom); Yk = ypr(FP.Bucket);
T = [T, array2table([B Yb K Yk], 'VariableNames', {'boom_x','boom_y','boom_z','boom_yaw','boom_pitch','boom_roll', ...
     'bkt_x','bkt_y','bkt_z','bkt_yaw','bkt_pitch','bkt_roll'})];
if ~exist('logName','var'), logName = '3d4_motion_log_mathworks_cycle'; end
out = fullfile(currentProject().RootFolder, '..', '..', '..', 'rl', [logName '.csv']);
writetable(T, out);
fprintf('Wrote %d rows to %s\n', height(T), out);
