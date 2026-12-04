function xdot = aerosonde_long_dynamics(x, u, P, wind_down)
%AEROSONDE_LONG_DYNAMICS  Nonlinear longitudinal equations of motion.
%
%   x = [u; w; q; theta; h]   body velocities [m/s], pitch rate [rad/s],
%                             pitch angle [rad], altitude [m]
%   u = [delta_e; delta_t]    elevator [rad] (positive = trailing edge down,
%                             which pitches the nose DOWN), throttle (0..1)
%   wind_down                 vertical wind in the inertial frame [m/s],
%                             positive downwards (an updraft is negative)
%
%   Aerodynamics follow Beard & McLain ch. 4: blended lift curve with stall,
%   parabolic drag polar, linear pitching moment.

if nargin < 4, wind_down = 0; end

ub = x(1); wb = x(2); q = x(3); th = x(4);
de = u(1); dt = u(2);

% Wind expressed in the body frame (wings level)
uw = -sin(th) * wind_down;
ww =  cos(th) * wind_down;
ur = ub - uw;  wr = wb - ww;          % air-relative velocity
Va = sqrt(ur^2 + wr^2);
alpha = atan2(wr, ur);

% Lift and drag coefficients
M = P.M_blend; a0 = P.alpha0;
sig = (1 + exp(-M*(alpha-a0)) + exp(M*(alpha+a0))) / ...
      ((1 + exp(-M*(alpha-a0))) * (1 + exp(M*(alpha+a0))));
CL_lin = P.C_L_0 + P.C_L_alpha*alpha;
CL = (1-sig)*CL_lin + sig*2*sign(alpha)*sin(alpha)^2*cos(alpha);
CD = P.C_D_p + CL_lin^2 / (pi*P.e*P.AR);

qbar = 0.5 * P.rho * Va^2 * P.S;
qn   = P.c * q / (2*Va);              % non-dimensional pitch rate

L  = qbar * (CL + P.C_L_q*qn + P.C_L_delta_e*de);
D  = qbar * (CD + P.C_D_q*qn + P.C_D_delta_e*de);
My = qbar * P.c * (P.C_m_0 + P.C_m_alpha*alpha + P.C_m_q*qn + P.C_m_delta_e*de);

% Rotate lift and drag from stability axes to body axes, add thrust
fx = -D*cos(alpha) + L*sin(alpha) + motor_thrust(Va, dt, P);
fz = -D*sin(alpha) - L*cos(alpha);

xdot = [ -q*wb - P.g*sin(th) + fx/P.mass;
          q*ub + P.g*cos(th) + fz/P.mass;
          My / P.Jy;
          q;
          ub*sin(th) - wb*cos(th) ];
end
