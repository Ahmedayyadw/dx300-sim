function r = trapref(t,t0,ang,vmax,amax)
% Trapezoidal (or triangular) move of size ang [rad] starting at t0,
% with speed limit vmax [rad/s] and acceleration limit amax [rad/s^2].
d = abs(ang); s = sign(ang); tau = t - t0;
ta = vmax/amax;                                   % time to reach vmax
if d < vmax*ta, ta = sqrt(d/amax); vmax = amax*ta; tc = 0;   % triangular
else, tc = (d - vmax*ta)/vmax; end                % cruise time
if tau <= 0, r = 0;
elseif tau < ta, r = 0.5*amax*tau^2;
elseif tau < ta + tc, r = 0.5*amax*ta^2 + vmax*(tau - ta);
elseif tau < 2*ta + tc, u = 2*ta + tc - tau; r = d - 0.5*amax*u^2;
else, r = d; end
r = s*r;
end
