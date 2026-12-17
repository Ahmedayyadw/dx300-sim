%% 3D-4: put the DX300 geometry into Excavator_Motion (in memory, the .slx is not saved)
% Excavator_Motion places its joints from the CAD frames P28Assembly.coordSys (all in one global CAD frame,
% x lateral, y forward, z up), NOT from the pin sheet. This script moves those frames to the DX300 v3 pins,
% puts the boom/arm/bucket centres of mass where the Python model has them (lc = 2.90 / 1.30 / 0.70 m along
% pivot -> next pin), and sets rod-like inertias I = m L^2/12 (as Python). Run after dx300_set_masses.
% Assembly pose = the pin-sheet pose; boom foot 0.120 m ahead of the swing axis and 1.85 m above ground (Python r0, z0).
% Slide joints: extension = pin distance - pin distance in the assembly pose (printed below; used by the exporter).
mdl = 'Excavator_Motion'; load_system(mdl);
dx300_set_masses
mws = get_param(mdl,'ModelWorkspace'); P = mws.getVariable('P28Assembly');
G = Excavator_Pin_Locations_global('DX300 v3');
S = struct('A1',G.Chassis.ToBoom,'A2',G.Chassis.ToBoomCyl,'B1',G.Boom.ToBoomCyl,'B2',G.Boom.ToStickCyl, ...
    'B3',G.Boom.ToStick,'C1',G.Stick.ToStickCyl,'C2',G.Stick.ToBucketCyl,'C3',G.Stick.ToBucketLinkage, ...
    'C4',G.Stick.ToBucket,'D1',G.Bucket.ToBucketLinkage,'D2',G.Bucket.ToCuttingEdge,'E1',G.Linkage.ToBucketCyl);
% Optional ESTIMATED J1 exchange. Keep v3 defaults for historical commands.
% Recompute extension commands relative to j1Zero before motion replay.
if exist('j1MountFile','var')
    [S,j1Zero] = j1_mounts(j1MountFile);
    clear j1MountFile
end
yA1 = P.coordSys(1).transform.translation(2) + 0.120;      % swing axis at CAD y = -1.6 (BaseToChassis)
zG  = P.coordSys(22).transform.translation(3);              % ground (BaseToGround)
o = [yA1, zG + 1.85] - S.A1(:)';                            % sheet (x,y) -> CAD (y,z)
cad = @(k) [S.(k)(1)+o(1), S.(k)(2)+o(2)];
map = {1,'A1'; 5,'A2'; 6,'A2'; 7,'B1'; 8,'B1'; 9,'B2'; 3,'B3'; 10,'C1'; 11,'C2'; 16,'C3'; 17,'C3'; ...
       4,'C4'; 12,'E1'; 14,'E1'; 15,'E1'; 13,'D1'};
old = P.coordSys;
for r = 1:size(map,1)
    k = map{r,1}; t = P.coordSys(k).transform.translation; t(2:3) = cad(map{r,2}); P.coordSys(k).transform.translation = t;
end
% slide frames: same fraction along base pin -> rod pin as in the CAD, axis rotated about x onto the new line
cyl = {18,5,7,'boom'; 19,6,8,'boom'; 20,9,10,'arm'; 21,11,12,'bucket'};
for r = 1:size(cyl,1)
    k = cyl{r,1}; a = cyl{r,2}; b = cyl{r,3};
    pa0 = old(a).transform.translation(2:3); pb0 = old(b).transform.translation(2:3); pk0 = old(k).transform.translation(2:3);
    pa = P.coordSys(a).transform.translation(2:3); pb = P.coordSys(b).transform.translation(2:3);
    s = dot(pk0(:)-pa0(:), pb0(:)-pa0(:))/norm(pb0-pa0)^2;
    t = P.coordSys(k).transform.translation; t(2:3) = pa + s*(pb-pa); P.coordSys(k).transform.translation = t;
    d0 = pb0-pa0; d1 = pb-pa; dphi = atan2(d1(2),d1(1)) - atan2(d0(2),d0(1));
    Rx = [1 0 0; 0 cos(dphi) -sin(dphi); 0 sin(dphi) cos(dphi)];
    R0 = old(k).transform.rotation; R1 = Rx*R0; P.coordSys(k).transform.rotation = R1;
    ax0 = abs(dot(R0(:,3), [0; d0(:)]/norm(d0))); ax1 = abs(dot(R1(:,3), [0; d1(:)]/norm(d1)));
    fprintf('%-7s slide frame %2d: |z . axis| before %.4f after %.4f (1 = aligned); L_assembly %.4f m\n', cyl{r,4}, k, ax0, ax1, norm(d1));
end
% centres of mass on the link lines (Python lc) and rod inertias
lnk = {1,'A1','B3',2.90,2330; 2,'B3','C4',1.30,1050; 3,'C4','D2',0.70,1120};
for r = 1:size(lnk,1)
    i = lnk{r,1}; pa = cad(lnk{r,2}); pb = cad(lnk{r,3}); L = norm(pb-pa); m = lnk{r,5};
    ip = P.bodyGroups(i).subGroups(1).inertialProperties;
    c = ip.centerOfMass; c(2:3) = pa + lnk{r,4}*(pb-pa)/L; ip.centerOfMass = c;
    Ic = m*L^2/12; ip.momentsOfInertia = [Ic; Ic; Ic]; ip.productsOfInertia = [0; 0; 0];
    P.bodyGroups(i).subGroups(1).inertialProperties = ip;
    fprintf('%-7s L %.3f m, CoM %.2f m from pivot, I %.0f kg m^2\n', P.bodyGroups(i).name, L, lnk{r,4}, Ic);
end
mws.assignin('P28Assembly', P);
disp('DX300 pins, CoMs and inertias set in the model workspace (not saved to the .slx).')
