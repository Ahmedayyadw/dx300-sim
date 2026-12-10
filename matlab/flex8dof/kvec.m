function K = kvec(q,p)
% Joint stiffness matrix K(q). Boom spring depends on the boom angle q(2)
% through the real cylinder geometry; swing, arm and bucket stay at the
% fixed mid-stroke values in p.k until their pins are known.
%   L(q2) = |C(q2) - B|,  x = L - L_closed
%   V_A = A_A*x + Vh,  V_B = A_B*(stroke - x) + Vh
%   k2  = beta*(A_A^2/V_A + A_B^2/V_B) * (dL/dq2)^2
k = p.k;
if isfield(p,'pins')
    e = 1e-6;  L = @(t) boomcyl_len(t,p);
    Lc  = L(q(2));
    arm = (L(q(2)+e) - L(q(2)-e))/(2*e);                 % moment arm dL/dq2 [m]
    x   = min(max(Lc - p.pins.Lclosed, 0), p.cyl(1,3));  % extension, kept inside the stroke
    AA  = pi/4*p.cyl(1,1)^2;  AB = AA - pi/4*p.cyl(1,2)^2;   % equivalent pair (bore*sqrt(2))
    VA  = AA*x + p.Vh;  VB = AB*(p.cyl(1,3) - x) + p.Vh;
    k(2) = p.beta*(AA^2/VA + AB^2/VB) * arm^2;
end
if isfield(p,'arm_bucket_pins') && p.arm_bucket_pins     % step 5: arm and bucket from their pins
    [L3, a3] = arm_cyl(q(3), p);  [L4, a4] = bucket_cyl(q(4), p);
    Ls = [L3 L4];  as = [a3 a4];  Lc = [p.pins_ab.L3_closed p.pins_ab.L4_closed];
    for j = 1:2
        A2 = pi/4*p.cyl(j+1,1)^2;  B2 = A2 - pi/4*p.cyl(j+1,2)^2;  s2 = p.cyl(j+1,3);
        xj = min(max(Ls(j) - Lc(j), 0), s2);
        k(j+2) = p.beta*(A2^2/(A2*xj + p.Vh) + B2^2/(B2*(s2 - xj) + p.Vh)) * as(j)^2;
    end
end
K = diag(k);
end

function L = boomcyl_len(t,p)
% Boom cylinder pin-to-pin length at boom angle t (angle of A->D from horizontal).
a = t - p.pins.thref;  R = [cos(a) -sin(a); sin(a) cos(a)];
C = R*p.pins.Cref(:);  L = norm(C - p.pins.B(:));
end
