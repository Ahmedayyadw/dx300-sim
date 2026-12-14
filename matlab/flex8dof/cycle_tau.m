function tau = cycle_tau(t, x, p, ref, ub)
% Lab 21 drive torques: swing, arm, bucket follow the cycle with the model's actuator position loop,
%   tau = G(q_ref) + Kp*(th_ref - th) + Kd*(qd_ref - thd),  th_ref = q_ref + K(q_ref) \ G(q_ref)
% (pre-squeezed oil spring, Lesson 9); the boom gets the sampled economical-PD command ub.
% Same as dx300sim/flex8dof_cycle.CyclePD.
[qr, qdr] = cycle_eval(ref, t);
G = Gvec(qr, p);  thr = qr + kvec(qr, p) \ G;
tau = G + p.Kp*(thr - x(9:12)) + p.Kd*(qdr - x(13:16));
tau(2) = ub;
end
