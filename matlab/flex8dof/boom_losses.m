function tl = boom_losses(q, thd2, p)
% Torque lost on the boom actuator: cylinder friction (Coulomb + viscous) and the pump-flow limit
% -Q/A_rod <= v <= Q/A_head on the rod speed v = r*thd2, as a stiff throttle.
% Same as dx300sim/flex8dof.py boom_losses.
b = p.cyl(1,1); rr = p.cyl(1,2); AA = pi/4*b^2; AB = AA - pi/4*rr^2;
r = abs(boom_arm(q(2), p));  v = r*thd2;
tf = r*(p.Fc*tanh(v/p.v_eps) + p.cv*v);
w_hi = p.Q/AA/r;  w_lo = -p.Q/AB/r;
if thd2 > w_hi, tq = p.c_flow*(thd2 - w_hi); elseif thd2 < w_lo, tq = p.c_flow*(thd2 - w_lo); else, tq = 0; end
tl = tf + tq;
end
