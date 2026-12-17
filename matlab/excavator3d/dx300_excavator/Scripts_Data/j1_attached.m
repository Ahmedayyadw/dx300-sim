% Independent inverse dynamics on the constant-payload lift/swing only.
% Use identical motion setup. No soil input, imposed acceleration or payload wrench.
root=fullfile(currentProject().RootFolder,'..','..','..');
C=readtable(fullfile(root,'rl','3d4_cycle_sand_stiffdig_dx300geom.csv'));
ledger=readtable(fullfile(root,'rl','j1_l25.csv'));
massSet=unique(ledger.payload_kg(strcmp(ledger.soil,'sand') & strcmp(ledger.objective,'total')));
assert(isscalar(massSet) && massSet>0)
previewReplay=false; timingCase='halfstep';
scriptText=extractAfter(string(fileread(which('dx300_review_motion'))),"zero swing');");
assert(contains(scriptText,"dx300_set_pins"));
eval(char(extractBefore(scriptText,"simOut = sim(")));
mws=get_param(mdl,'ModelWorkspace');
P=mws.getVariable('P28Assembly');
assert(strcmp(P.bodyGroups(3).name,'Bucket') && bucketLoadsActive==0)
ip=P.bodyGroups(3).subGroups(1).inertialProperties;
assert(abs(ip.mass-1120)<1e-6)
ip.momentsOfInertia=ip.momentsOfInertia*(1+massSet/ip.mass);
ip.mass=ip.mass+massSet;
P.bodyGroups(3).subGroups(1).inertialProperties=ip;
mws.assignin('P28Assembly',P);
fprintf('Fixed bucket plus load %.9f kg, only lift and swing are comparable\n',ip.mass)
simOut=sim(mdl,'StopTime',num2str(C.t(end)),'SimMechanicsOpenEditorOnUpdate','off');
logName='j1_attached_motion';
dx300_export_motion_log
