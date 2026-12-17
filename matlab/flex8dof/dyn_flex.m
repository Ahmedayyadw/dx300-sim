function xd = dyn_flex(t,x,p)
% 8-DOF flexible-joint model, x = [q; qd; th; thd] (16 states)
q = x(1:4); qd = x(5:8); th = x(9:12); thd = x(13:16);
s   = kvec(q,p)*(th-q) + p.D*(thd-qd);                   % spring (k_boom depends on q2) + damper
if isfield(p,'tau_fn')                                  % custom controller (Lab 21: run_10_cycle.m)
    tau = p.tau_fn(t, x, p);
else
    tau = p.tau0 + p.Kp*(p.th0 + p.ref(t) - th) - p.Kd*thd; % actuator position loop
end
if isfield(p,'sat') && p.sat                            % relief valves limit the drive torque
    [tmin,tmax] = relief_limits(q,p);  tau = min(max(tau,tmin),tmax);
end
if isfield(p,'boom_losses') && p.boom_losses           % boom friction + pump-flow limit
    tau(2) = tau(2) - boom_losses(q, thd(2), p);
end
if isfield(p,'elastic_gradient') && p.elastic_gradient
    assert(~(isfield(p,'relief_cap') && p.relief_cap), 'Incompatible spring cap')
    % K is diagonal and separable. Differentiate at fixed deflection.
    % Use a wider stencil than the nested 1e-6 rad moment-arm difference.
    e = 1e-5;
    dK = diag(kvec(q+e,p)-kvec(q-e,p))/(2*e);
    link = s - 0.5*dK.*(th-q).^2;
else
    link = s;
end
if isfield(p,'tau_ext'), link = link + p.tau_ext; end
qdd  = Mmat(q,p) \ (link - hvec(q,qd,p) - Gvec(q,p));
thdd = p.J \ (tau - p.B*thd - s);
xd = [qd; qdd; thd; thdd];
end
