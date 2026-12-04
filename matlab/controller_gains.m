function K = controller_gains()
%CONTROLLER_GAINS  Pitch attitude hold gains (see s2_controller_design.m).
%
%   Control law, in "nose-up" units (u_c = -delta_e):
%       u_c = Ki*integral(theta_c - theta) - Kp*theta - Kq*q
%       delta_e = delta_e_trim - u_c       (then saturated)
%
%   Kq is the pitch damper (inner loop). Kp and Ki act on pitch angle. P and
%   D act on the measurement rather than the error (I-PD form), so a step in
%   the command does not kick the elevator.
K.Kp = 3.0;     % [rad elevator / rad pitch]
K.Ki = 5.0;     % [1/s]
K.Kq = 0.2;     % [rad elevator / (rad/s)]
end
