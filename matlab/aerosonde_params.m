function P = aerosonde_params()
%AEROSONDE_PARAMS  Aerosonde UAV mass, geometry, aerodynamic and propulsion data.
%
%   Source: R. W. Beard and T. W. McLain, "Small Unmanned Aircraft: Theory
%   and Practice", Princeton University Press, 2012, together with the
%   current Aerosonde parameter file published by the authors in the book's
%   companion code (github.com/randybeard/mavsim_public,
%   parameters/aerosonde_parameters.m). The book's printed first edition
%   lists an older coefficient set (e.g. Cm_alpha = -0.38); this project uses
%   the updated set from the companion code.
%
%   Units are SI. Angles in radians.

% Physical constants
P.g   = 9.81;        % gravity [m/s^2]
P.rho = 1.2682;      % air density used by Beard & McLain [kg/m^3]

% Mass and inertia
P.mass = 11.0;       % [kg]
P.Jy   = 1.135;      % pitch moment of inertia [kg m^2]

% Geometry
P.S  = 0.55;         % wing area [m^2]
P.b  = 2.8956;       % wing span [m]
P.c  = 0.18994;      % mean aerodynamic chord [m]
P.e  = 0.9;          % Oswald efficiency
P.AR = P.b^2 / P.S;  % aspect ratio

% Longitudinal aerodynamic coefficients
P.C_L_0       = 0.23;
P.C_L_alpha   = 5.61;
P.C_L_q       = 7.95;
P.C_L_delta_e = 0.13;
P.C_D_0       = 0.043;
P.C_D_p       = 0.0;     % parasitic drag used in the parabolic drag polar
P.C_D_q       = 0.0;
P.C_D_delta_e = 0.0135;
P.C_m_0       = 0.0135;
P.C_m_alpha   = -2.74;
P.C_m_q       = -38.21;
P.C_m_delta_e = -0.99;
P.M_blend     = 50;      % stall blending rate
P.alpha0      = 0.47;    % stall angle [rad]

% Propeller and motor (Beard & McLain propulsion model)
P.D_prop  = 20 * 0.0254;           % prop diameter [m]
P.KV      = 60 / (2*pi*145);       % back-EMF constant [V s/rad]
P.KQ      = P.KV;                  % torque constant [N m/A]
P.R_motor = 0.042;                 % [ohm]
P.i0      = 1.5;                   % no-load current [A]
P.V_max   = 3.7 * 12;              % 12-cell battery [V]
P.C_Q2 = -0.01664;  P.C_Q1 = 0.004970;  P.C_Q0 = 0.005230;
P.C_T2 = -0.1079;   P.C_T1 = -0.06044;  P.C_T0 = 0.09357;

% Flight condition and limits used in this project
P.Va_trim     = 25;                % trim airspeed [m/s], wings level
P.delta_e_max = deg2rad(25);       % elevator travel limit [rad]
end
