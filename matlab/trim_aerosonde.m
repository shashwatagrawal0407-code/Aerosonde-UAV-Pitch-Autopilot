function [x0, u0] = trim_aerosonde(P, Va)
%TRIM_AEROSONDE  Wings-level, constant-altitude trim at airspeed Va.
%   Finds angle of attack, elevator and throttle that zero the u, w and q
%   accelerations with theta = alpha (flight path angle zero).
if nargin < 2, Va = P.Va_trim; end
cost = @(z) sum(trim_residual(z, P, Va).^2);
opts = optimset('TolX', 1e-12, 'TolFun', 1e-16, 'MaxFunEvals', 2e4, 'MaxIter', 2e4);
z = fminsearch(cost, [0.05; -0.1; 0.5], opts);
z = fminsearch(cost, z, opts);                  % restart to polish
res = trim_residual(z, P, Va);
if max(abs(res)) > 1e-6
    error('Trim did not converge (residual %.2e).', max(abs(res)));
end
alpha = z(1);
x0 = [Va*cos(alpha); Va*sin(alpha); 0; alpha; 0];
u0 = [z(2); z(3)];
end

function r = trim_residual(z, P, Va)
alpha = z(1);
x = [Va*cos(alpha); Va*sin(alpha); 0; alpha; 0];
f = aerosonde_long_dynamics(x, [z(2); z(3)], P, 0);
r = f(1:3);
end
