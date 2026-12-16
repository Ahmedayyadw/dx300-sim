%% 3D-4: lock the machine base for the Python cross-check (in memory, the .slx is not saved)
% Excavator_Motion stands on a Bushing Joint (Ground Joint) whose heave Pz and tilts Rx, Ry are free and held only
% by 8 track contact springs, so the machine can rock. The Python 8-DOF model has a rigid base. This script puts
% very stiff, well-damped springs on Pz, Rx, Ry so the base cannot move. Undo: bdclose('Excavator_Motion').
mdl = 'Excavator_Motion'; load_system(mdl);
b = find_system(mdl, 'LookUnderMasks','all', 'FollowLinks','on', 'MatchFilter',@Simulink.match.allVariants, 'Name','Bushing Joint');
assert(numel(b) == 1, 'expected one Bushing Joint, found %d', numel(b));
b = b{1};
if ~strcmp(get_param(b, 'LinkStatus'), 'resolved'), set_param(b, 'LinkStatus', 'restore'); end   % Simscape blocks must stay linked
par = get_param(b, 'Parent'); try, if ~any(strcmp(get_param(par, 'LinkStatus'), {'none','inactive'})), set_param(par, 'LinkStatus', 'inactive'); end, catch, end
for ax = {'Pz','Rx','Ry'}
    a = ax{1};
    if a(1) == 'P', k = '1e10'; c = '1e8'; ku = 'N/m'; cu = 'N/(m/s)';
    else,           k = '1e10'; c = '1e8'; ku = 'N*m/rad'; cu = 'N*m/(rad/s)'; end
    set_param(b, [a 'SpringStiffness'], k, [a 'SpringStiffnessUnits'], ku, [a 'DampingCoefficient'], c, [a 'DampingCoefficientUnits'], cu);
end
fprintf('Base locked: %s (Pz, Rx, Ry stiffness 1e10, damping 1e8)\n', b);
