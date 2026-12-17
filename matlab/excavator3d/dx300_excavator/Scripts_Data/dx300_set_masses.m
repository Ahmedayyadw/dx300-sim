%% 3D-4: give the Excavator_Motion CAD bodies the masses of the Python 8-DOF model
% Changes only the model-workspace variable P28Assembly in memory (the .slx file is not saved).
% Boom 2330 kg and arm 1050 kg OFFICIAL, bucket 1120 kg placeholder (same as Python); cylinders, pistons and
% links x 0.001 because the Python model has no cylinder/link masses. Inertias scale with the mass;
% centres of mass stay those of the MathWorks CAD (Python: lc = 2.90 / 1.30 / 0.70 m).
% Undo: close the model without saving (bdclose('Excavator_Motion')).
mdl = 'Excavator_Motion'; load_system(mdl);
mws = get_param(mdl, 'ModelWorkspace'); P = mws.getVariable('P28Assembly');
target = containers.Map({'Boom','Stick','Bucket'}, {2330, 1050, 1120});
for i = 1:numel(P.bodyGroups)
    nm = char(P.bodyGroups(i).name);
    if any(strcmp(nm, {'ExcavatorBase','Chassis'})), continue, end
    m0 = 0; for j = 1:numel(P.bodyGroups(i).subGroups), m0 = m0 + P.bodyGroups(i).subGroups(j).inertialProperties.mass; end
    if isKey(target, nm), s = target(nm)/m0; elseif m0 > 1, s = 1e-3; else, s = 1; end   % idempotent
    for j = 1:numel(P.bodyGroups(i).subGroups)
        ip = P.bodyGroups(i).subGroups(j).inertialProperties;
        ip.mass = ip.mass*s; ip.momentsOfInertia = ip.momentsOfInertia*s; ip.productsOfInertia = ip.productsOfInertia*s;
        P.bodyGroups(i).subGroups(j).inertialProperties = ip;
    end
    fprintf('%-20s %9.1f -> %9.1f kg\n', nm, m0, m0*s);
end
mws.assignin('P28Assembly', P);
disp('P28Assembly updated in the model workspace (not saved to the .slx).')
