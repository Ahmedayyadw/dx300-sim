%% List the CAD body groups of Excavator_Motion (model workspace variable P28Assembly) and their masses
load_system('Excavator_Motion');
P = get_param('Excavator_Motion','ModelWorkspace').getVariable('P28Assembly');
disp(fieldnames(P)); disp(fieldnames(P.bodyGroups(1)));
for i = 1:numel(P.bodyGroups)
    g = P.bodyGroups(i); nm = '';
    for f = {'name','Name','partName','id'}, if isfield(g, f{1}), nm = string(g.(f{1})); break; end, end
    m = 0; for j = 1:numel(g.subGroups), m = m + g.subGroups(j).inertialProperties.mass; end
    fprintf('%2d  %-30s  %9.1f kg  (%d subgroups)\n', i, nm, m, numel(g.subGroups));
end
