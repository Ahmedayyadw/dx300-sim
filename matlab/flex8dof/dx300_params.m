function p = dx300_params()
% DX300 front attachment parameters for the 8-DOF flexible-joint model.
% (PH) = placeholder -> replace with DX300 shop-manual / CAD values.
% Sources (Dec 2026): LCA-BR = Doosan DX300LCA brochure, Technical Specifications
%   (cowdinsa.com/uploads/File/pdfs/doosan/DX300LCA_low.pdf); M = DX300LC shop manual
%   SP000015 p.14/p.66 (same front as DX300LCA); LCA-SM = DX300LCA shop manual
%   Pub. 950106-00075E (SP002026, SP002028, SP000031). DERIVED = own calculation.
p.g  = 9.81;
p.r0 = 0.120; p.z0 = 1.85;           % boom foot pin: radius from swing axis, height. Shahna et al. 2026
                                     % (Preprints.org 202610.1019, DX300LC-5); Lab 23 identified 0.101/1.761. Was 0.60/2.00 (PH)
p.L  = [6.245 3.10 1.60];            % boom 6.245, arm 3.10 (official, LCA-BR); bucket (PH)
p.lc = [2.90 1.30 0.70];             % pin -> centre of mass [m] (PH)
p.m  = [2330 1050 1120];             % boom 2330, arm 1050 (official, M p.14); bucket 1120
                                     % (repo source S5 p.21; DX300LC lift chart says 1091 -> VERIFY)
p.Ic = p.m .* p.L.^2 / 12;           % slender-link inertia about COM
p.I1 = 6.0e4;                        % upper structure about swing axis [kg m^2] (PH)

% Joint springs = oil stiffness  k = beta*(AA^2/VA + AB^2/VB) * (dL/dq)^2
p.beta = 1.5e9;  p.Vh = 0.003;       % bulk modulus [Pa], dead volume per side [m^3] (PH)
% cylinders: [bore, rod, stroke, moment arm dL/dq]   (boom = equivalent pair)
% bore/rod/stroke official DX300LCA (LCA-BR "Hydraulic Cylinders"); moment arms still (PH)
% NOTE: boom stroke is 1.440 m for DX300LCA; the -5/-7 machines and Labs 03-14 use 1.450 m.
p.cyl = [ 0.140*sqrt(2) 0.095*sqrt(2) 1.440 0.80;   % boom, 2 x 140x95x1440
          0.150         0.105         1.755 0.70;   % arm,  150x105x1755
          0.140         0.090         1.150 0.50];  % bucket, 140x90x1150
k = zeros(1,4);
for i = 1:3
    AA = pi/4*p.cyl(i,1)^2;  AB = AA - pi/4*p.cyl(i,2)^2;
    VA = AA*p.cyl(i,3)/2 + p.Vh;  VB = AB*p.cyl(i,3)/2 + p.Vh;   % mid-stroke
    k(i+1) = p.beta*(AA^2/VA + AB^2/VB) * p.cyl(i,4)^2;
end
% swing: motor 194.5 cc/rev (official, LCA-SM SP000031); gearbox 21.968 (LCA-SM SP002028)
% x ring/pinion ~5.9 -> total ig = 1280 rpm / 9.9 rpm ~ 129.3 (DERIVED); Vm (PH)
Dm = 194.5e-6/(2*pi); Vm = 0.002; ig = 1280/9.9;
p.Dm = Dm;  p.ig = ig;                              % kept for forces.m (swing motor pressure)
k(1) = 2*p.beta*Dm^2/Vm * ig^2;
p.k = k;  p.K = diag(k);

% Boom pins in the A frame (x forward, y up), ESTIMATED from the drawing (4.4 mm/px),
% same as dx300sim/dx300_params.py. Closed length 2.010 m: repo value, NOT confirmed
% by any found DX300LCA source -> (PH) until measured. Used by kvec.m for k_boom(q2).
p.pins.thref   = atan2(-0.682, 6.208);   % boom angle of the drawing pose, about -6.3 deg
p.pins.B       = [0.571 -0.695];         % cylinder base on the upper structure
p.pins.Cref    = [2.629  0.850];         % rod eye on the boom at thref
p.pins.Lclosed = 2.010;                  % boom cylinder closed length [m] (PH)

% Step 5: arm and bucket cylinder geometry (full model, default ON). Pins of the Simscape model
% dx300_excavator, Design A (boom pins DX300, arm/bucket MathWorks defaults -> ESTIMATED).
p.arm_bucket_pins = true;
p.pins_ab.B2 = [1.80504051576855 4.12687305508009];  p.pins_ab.B3 = [5.7103 3.2293];
p.pins_ab.C1 = [5.66423534711258 4.26413744604679];  p.pins_ab.C2 = [6.45282899816691 3.64176675384092];
p.pins_ab.C3 = [7.23751289059799 1.59793868517682];  p.pins_ab.C4 = [7.59575593435569 0.933947442765286];
p.pins_ab.E1 = [8.02253937172816 2.04405382045514];  p.pins_ab.D1 = [8.14673051743287 1.33929256596639];
p.pins_ab.q3_ref = deg2rad(-74.49);  p.pins_ab.q4_ref = deg2rad(-16.92);
p.pins_ab.L3_closed = arm_cyl(p.pins_ab.q3_ref, p) - p.cyl(2,3)/2;      % Design-A pose = mid-stroke (PH)
p.pins_ab.L4_closed = bucket_cyl(p.pins_ab.q4_ref, p) - p.cyl(3,3)/2;
p.J = diag([0.05*ig^2, 2*150*0.8^2, 150*0.7^2, 100*0.5^2]);  % actuator inertia (PH)
p.B = diag([2e3 5e3 3e3 1e3]);                                % actuator friction (PH)

% Initial pose, equilibrium, damping, actuator position loop
p.q0   = deg2rad([0 30 -80 -60])';
p.tau0 = Gvec(p.q0,p);
p.th0  = p.q0 + kvec(p.q0,p) \ p.tau0;
M0     = Mmat(p.q0,p);
p.D  = diag(2*0.05*sqrt(k(:).*diag(M0)));             % 5% spring damping
p.Kp = 0.5*p.K;
p.Kd = diag(2*0.9*sqrt(diag(p.Kp).*(diag(p.J)+diag(M0))));
p.ref = @(t) deg2rad([10*(t>=3), 5*(t>=1), 0, 0])';  % swing +10 deg @3 s, boom +5 deg @1 s
end
