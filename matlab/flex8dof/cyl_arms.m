function arms = cyl_arms(q, p)
% Signed moment arms [m] of the boom, arm and bucket cylinders at pose q
% (< 0: extending the cylinder lowers the joint angle).
if isfield(p,'arm_bucket_pins') && p.arm_bucket_pins
    [~, a3] = arm_cyl(q(3), p);  [~, a4] = bucket_cyl(q(4), p);
    arms = [boom_arm(q(2),p), a3, a4];
else
    arms = [boom_arm(q(2),p), p.cyl(2,4), p.cyl(3,4)];
end
end
