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
K = diag(k);
end

function L = boomcyl_len(t,p)
% Boom cylinder pin-to-pin length at boom angle t (angle of A->D from horizontal).
a = t - p.pins.thref;  R = [cos(a) -sin(a); sin(a) cos(a)];
C = R*p.pins.Cref(:);  L = norm(C - p.pins.B(:));
end
