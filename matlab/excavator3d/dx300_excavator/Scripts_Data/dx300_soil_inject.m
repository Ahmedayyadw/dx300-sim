%% 3D-3: feed the Python (Lab 25) soil load into Excavator_Motion (in memory, the .slx is not saved)
% With bucketLoadsActive = false the BucketLoadsInactive variant feeds two zero Constants (world Y and Z force at
% the bucket centre of mass, in kN). They are replaced by From Workspace blocks reading soilFy / soilFz, and the
% External Force and Torque block (BucketForces) gets a world-X torque input fed from soilTx (kN m): the moment
% that moves the tip soil force to the centre of mass. Idempotent. Undo: bdclose('Excavator_Motion').
mdl = 'Excavator_Motion'; load_system(mdl);
ff = @(n) find_system(mdl, 'LookUnderMasks','all', 'FollowLinks','on', 'MatchFilter',@Simulink.match.allVariants, 'Name', n);
fw = @(blk, var) set_param(blk, 'VariableName', var, 'Interpolate', 'on', 'OutputAfterFinalValue', 'Setting to zero', 'SampleTime', '0');
inact = ff('BucketLoadsInactive'); inact = inact{1};
try, if ~any(strcmp(get_param(inact, 'LinkStatus'), {'none','inactive'})), set_param(inact, 'LinkStatus', 'inactive'); end, catch, end
c = find_system(inact, 'SearchDepth', 1, 'BlockType', 'Constant');
for i = 1:numel(c)
    pc = get_param(c{i}, 'PortConnectivity'); dst = getfullname(pc(end).DstBlock);
    if contains(dst, 'ForceY'), v = 'soilFy'; else, v = 'soilFz'; end
    pos = get_param(c{i}, 'Position'); lh = get_param(c{i}, 'LineHandles'); delete_line(lh.Outport); delete_block(c{i});
    nb = [inact '/' v 'WS']; add_block('simulink/Sources/From Workspace', nb, 'Position', pos); fw(nb, v);
    [~, dn] = fileparts(dst); add_line(inact, [v 'WS/1'], [get_param(dst, 'Name') '/1']);
    fprintf('soil force: %s -> %s\n', v, dst);
end
bf = ff('BucketForces'); bf = bf{1}; sys = get_param(bf, 'Parent');
try, if ~any(strcmp(get_param(sys, 'LinkStatus'), {'none','inactive'})), set_param(sys, 'LinkStatus', 'inactive'); end, catch, end
if ~strcmp(get_param(bf, 'EnableTorqueX'), 'on')
    set_param(bf, 'EnableTorqueX', 'on', 'TorqueResolutionFrame', 'World');
    conv = find_system(sys, 'SearchDepth', 1, 'Name', sprintf('Simulink-PS\nConverter'));
    add_block(conv{1}, [sys '/PS_Tx']); set_param([sys '/PS_Tx'], 'Unit', 'kN*m');
    add_block('simulink/Sources/From Workspace', [sys '/soilTxWS']); fw([sys '/soilTxWS'], 'soilTx');
    add_line(sys, 'soilTxWS/1', 'PS_Tx/1');
    ph = get_param(bf, 'PortHandles'); cand = [ph.LConn ph.RConn];
    free = cand(arrayfun(@(h) get_param(h, 'Line') == -1, cand));
    assert(numel(free) == 1, 'expected one free port on BucketForces, found %d', numel(free));
    pt = get_param([sys '/PS_Tx'], 'PortHandles'); add_line(sys, pt.RConn(1), free(1));
    fprintf('soil torque: soilTx -> %s (torque X, world frame)\n', bf);
end
