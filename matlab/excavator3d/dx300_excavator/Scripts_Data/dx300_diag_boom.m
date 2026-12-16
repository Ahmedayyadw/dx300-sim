%% 3D-4 diagnostic: where does BoomFrc come from, and where are the CAD centres of mass?
mdl = 'Excavator_Motion'; load_system(mdl);
P = get_param(mdl,'ModelWorkspace').getVariable('P28Assembly');
for i = 1:3
    ip = P.bodyGroups(i).subGroups(1).inertialProperties;
    fprintf('%-7s mass %7.1f kg, CoM [%s] (CAD units/frame)\n', P.bodyGroups(i).name, ip.mass, num2str(ip.centerOfMass(:)', '%9.3f'));
end
for nm = {'BoomFrc','StickFrc','BucketFrc'}
    L = find_system(mdl,'FindAll','on','LookUnderMasks','all','FollowLinks','on','type','line','Name',nm{1});
    for h = L(:)'
        fprintf('%-9s <- %s\n', nm{1}, getfullname(get_param(h,'SrcBlockHandle')));
    end
end
cyl = find_system(mdl,'LookUnderMasks','all','FollowLinks','on','RegExp','on','Name','(?i)boom.*cyl');
fprintf('%s\n', cyl{:});
