function out = simulate_nonlinear(P, x0, u0, K, t, theta_cmd, wind_down, anti_windup)
%SIMULATE_NONLINEAR  Closed-loop pitch hold on the full nonlinear model.
%   Fixed-step RK4. Elevator is limited to +/- P.delta_e_max (absolute
%   deflection). The integrator stops while the elevator is saturated and
%   the error would push it further (simple anti-windup). Throttle is held
%   at its trim value.
%
%   t          time vector [s] (uniform step)
%   theta_cmd  pitch command at each time [rad] (absolute, not perturbation)
%   wind_down  vertical wind at each time [m/s], positive down
%   anti_windup  true (default) or false

if nargin < 8, anti_windup = true; end

dt = t(2) - t(1);
N  = numel(t);
x  = x0;  z = 0;
X  = zeros(5, N);  DE = zeros(1, N);  VA = zeros(1, N);  AL = zeros(1, N);
for k = 1:N
    th_err = theta_cmd(k) - x(4);
    uc = K.Ki*z - K.Kp*(x(4) - x0(4)) - K.Kq*x(3);    % nose-up command
    de_raw = u0(1) - uc;
    de = min(max(de_raw, -P.delta_e_max), P.delta_e_max);
    saturated = (de ~= de_raw);
    X(:,k) = x;  DE(k) = de;
    uw = -sin(x(4))*wind_down(k);  ww = cos(x(4))*wind_down(k);
    VA(k) = hypot(x(1)-uw, x(2)-ww);  AL(k) = atan2(x(2)-ww, x(1)-uw);
    if k == N, break; end
    % anti-windup: freeze integrator if saturated and error drives further in
    if ~(anti_windup && saturated && sign(th_err) == sign(uc))
        z = z + dt * th_err;
    end
    u = [de; u0(2)];  w = wind_down(k);
    k1 = aerosonde_long_dynamics(x,           u, P, w);
    k2 = aerosonde_long_dynamics(x + dt/2*k1, u, P, w);
    k3 = aerosonde_long_dynamics(x + dt/2*k2, u, P, w);
    k4 = aerosonde_long_dynamics(x + dt*k3,   u, P, w);
    x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
out.t = t;  out.x = X;  out.delta_e = DE;  out.Va = VA;  out.alpha = AL;
end
