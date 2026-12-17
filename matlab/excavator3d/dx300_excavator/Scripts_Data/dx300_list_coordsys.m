%% List the CAD coordinate systems (pin frames) of Excavator_Motion: P28Assembly.coordSys
load_system('Excavator_Motion');
P = get_param('Excavator_Motion','ModelWorkspace').getVariable('P28Assembly');
disp(fieldnames(P.coordSys(1)));
for k = 1:numel(P.coordSys)
    c = P.coordSys(k); nm = '';
    for f = {'name','Name','id'}, if isfield(c, f{1}), nm = string(c.(f{1})); break; end, end
    par = ''; if isfield(c,'parent'), par = string(c.parent); elseif isfield(c,'bodyGroup'), par = string(c.bodyGroup); end
    fprintf('%2d  %-34s %-14s  t = [%s]\n', k, nm, par, num2str(c.transform.translation(:)', '%10.4f'));
end
