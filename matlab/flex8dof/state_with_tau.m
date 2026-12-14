function x = state_with_tau(q, p, tau)
% Model state at rest (qd = thd = 0) whose oil springs deliver exactly the torques tau
% (th = q + K \ tau). With tau = G(q) it holds still; with more torque it starts to accelerate,
% so pin_forces.m on this state includes the inertia of that first instant.
x = [q; zeros(4,1); q + kvec(q, p) \ tau(:); zeros(4,1)];
end
