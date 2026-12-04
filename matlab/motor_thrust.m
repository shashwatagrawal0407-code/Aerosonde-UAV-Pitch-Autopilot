function T = motor_thrust(Va, delta_t, P)
%MOTOR_THRUST  Propeller thrust [N] from airspeed and throttle setting (0..1).
%   Solves the motor/prop torque balance for propeller speed, then uses the
%   thrust coefficient fit against advance ratio (Beard & McLain).
V_in = P.V_max * delta_t;
a = P.rho * P.D_prop^5 * P.C_Q0 / (2*pi)^2;
b = P.rho * P.D_prop^4 * P.C_Q1 * Va / (2*pi) + P.KQ * P.KV / P.R_motor;
c = P.rho * P.D_prop^3 * P.C_Q2 * Va^2 - P.KQ * V_in / P.R_motor + P.KQ * P.i0;
Omega = (-b + sqrt(b^2 - 4*a*c)) / (2*a);       % prop speed [rad/s]
J  = 2*pi*Va / (Omega * P.D_prop);              % advance ratio
CT = P.C_T2*J^2 + P.C_T1*J + P.C_T0;
T  = P.rho * (Omega/(2*pi))^2 * P.D_prop^4 * CT;
end
