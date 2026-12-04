function L = loop_at_elevator(A, B, K)
%LOOP_AT_ELEVATOR  Open-loop transfer function broken at the elevator.
%   Both feedback paths (pitch and pitch rate) pass through the elevator, so
%   cutting the loop there gives the margins that actually matter. The
%   command is set to zero. Sign is chosen so that the closed loop is
%   1/(1+L), i.e. the usual negative-feedback convention for margin().
s = tf('s');
Bu = -B(:,1);                                   % input u_c = -delta_e
G_theta = tf(ss(A, Bu, [0 0 0 1], 0));          % theta / u_c
G_q     = tf(ss(A, Bu, [0 0 1 0], 0));          % q / u_c
L  = (K.Kp + K.Ki/s) * G_theta + K.Kq * G_q;
L  = minreal(L, 1e-6);
end
