function T = j1_v3_reference(root,folder)
% Opt-in motion commands for dx300_set_pins. Never write to the model or legacy inputs.
raw = readmatrix(fullfile(folder,'sand.txt'));
old = readtable(fullfile(root,'rl','3d4_cycle_sand_stiffdig_dx300geom.csv'));
assert(max(abs(old.t-raw(:,1)))<1e-9 && max(abs(old.swing_deg-rad2deg(raw(:,2))))<=5.01e-5)
file = fullfile(folder,'v3_reference.csv');
summary = fullfile(folder,'j1_v3.csv');
assert(~isfile(file) && ~isfile(summary))
[~,pins] = Excavator_Pin_Locations_global('DX300 v3');
p = dx300_params();
for j = 1:height(pins)
    v.(string(pins{j,1})) = pins{j,4:5};
end
angle2 = @(u) atan2(u(2),u(1));
b = angle2(v.B3-v.A1);
a = angle2(v.C4-v.B3);
k = angle2(v.D2-v.C4);
p.pins.B = v.A2-v.A1;
p.pins.Cref = v.B1-v.A1;
p.pins.thref = b;
p.pins_ab = v;
p.pins_ab.q3_ref = a-b;
p.pins_ab.q4_ref = k-a;
zero = [norm(v.B1-v.A2),norm(v.C1-v.B2),norm(v.E1-v.C2)];
L = zeros(height(old),3);
for j=1:height(old)
    d = raw(j,3)-b;
    L(j,:) = [norm([cos(d) -sin(d);sin(d) cos(d)]*p.pins.Cref'-p.pins.B'), ...
        arm_cyl(raw(j,4),p),bucket_cyl(raw(j,5),p)];
end
ext = (L-zero)*1000;
cmd = {'boom_ext_mm','stick_ext_mm','bucket_ext_mm'};
err = ext-old{:,cmd};
T = table(string(cmd)',zero',sqrt(mean(err.^2))',max(abs(err))', ...
    'VariableNames',{'axis','assembly_m','command_rms_mm','command_max_mm'});
% Export only kinematic channels. Force, moment and pressure must be
% recomputed for changed geometry before using this as a dynamic reference.
motion = old(:,[{'t','swing_deg'},cmd]);
motion{:,cmd} = ext;
writetable(motion,file)
writetable(T,summary)
end
