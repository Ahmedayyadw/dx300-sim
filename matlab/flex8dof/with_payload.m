function p = with_payload(p, payload_kg)
% Bucket + payload mass (empty bucket 1120 kg), slender-link inertia updated as in dx300_params.m.
p.m(3) = 1120 + payload_kg;
p.Ic = p.m .* p.L.^2 / 12;
end
