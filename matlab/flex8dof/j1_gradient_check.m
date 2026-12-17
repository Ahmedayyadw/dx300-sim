function j1_gradient_check()
% Probe the link equation independently by differentiating the full potential.
p = dx300_params();
q = deg2rad([0;10;-90;-60]);
p.sat = false;
p.tau_fn = @(t,x,p) zeros(4,1);
p.elastic_gradient = true;
a = q + [0;0.01;-0.01;0.01];
x = [q;zeros(4,1);a;zeros(4,1)];
dx = dyn_flex(0,x,p);
elastic = @(u) (a-u)'*kvec(u,p)*(a-u)/2;
E = eye(4)*1e-5;
grad = zeros(4,1);
for i=1:4
    grad(i) = (elastic(q+E(:,i))-elastic(q-E(:,i)))/2e-5;
end
err = norm(Mmat(q,p)*dx(5:8)+Gvec(q,p)+grad,inf);
fprintf('Potential gradient error %.9g Nm\n',err)
assert(err < 1)
end
