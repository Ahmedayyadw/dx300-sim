function ref = cycle_ref(wps, vmax, amax, dwell)
% Joint references through the waypoints (Lab 21). wps: struct array with fields name, q_deg
% (swing, boom, arm, bucket) and payload [kg] carried on the way TO that waypoint. Every joint follows
% a rest-to-rest trapezoid (vmax, amax), all joints of a segment take as long as the slowest one,
% then the pose is held for dwell seconds. Evaluate with cycle_eval(ref, t).
ref.wp = cell(1, numel(wps));
for i = 1:numel(wps), ref.wp{i} = deg2rad(wps(i).q_deg(:)); end
ref.vmax = vmax(:); ref.amax = amax(:); t = 0;
for i = 1:numel(wps)-1
    d = ref.wp{i+1} - ref.wp{i};  Tm = 0;
    for j = 1:4, Tm = max(Tm, tmin(abs(d(j)), ref.vmax(j), ref.amax(j))); end
    ref.seg(i) = struct('index', i, 'name', wps(i+1).name, 't_start', t, 't_end', t + Tm + dwell, ...
                        'd', d, 'T', Tm, 'payload', wps(i+1).payload);
    t = t + Tm + dwell;
end
ref.T = t;
end

function T = tmin(a, vmax, amax)
if a < 1e-15, T = 0; elseif a < vmax^2/amax, T = 2*sqrt(a/amax); else, T = a/vmax + vmax/amax; end
end
