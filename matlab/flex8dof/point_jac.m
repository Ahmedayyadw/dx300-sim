function J = point_jac(q, g, name)
% 2x3 Jacobian d(point)/d(q2, q3, q4) of a pin (e.g. 'D2' tip, 'C4' bucket pin), numerical.
J = zeros(2,3);  e = 1e-7;
for j = 1:3
    dq = zeros(4,1);  dq(j+1) = e;
    Pp = pin_positions(q + dq, g);  Pm = pin_positions(q - dq, g);
    J(:,j) = (Pp.(name) - Pm.(name))'/(2*e);
end
end
