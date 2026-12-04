function [sys_cl, Acl] = closed_loop_ss(A, B, K)
%CLOSED_LOOP_SS  Linear closed loop from theta command to [theta; delta_e].
%   Augmented state [u w q theta z], z = integral of pitch error.
Bu = -B(:,1);                       % nose-up input u_c = -delta_e
Aa = [A zeros(4,1); 0 0 0 -1 0];
Ba = [Bu; 0];
Kx = [0 0 -K.Kq -K.Kp K.Ki];        % u_c = Kx * [x; z]
Acl = Aa + Ba*Kx;
Br  = [0; 0; 0; 0; 1];
C   = [0 0 0 1 0;                   % theta
       -Kx];                        % delta_e perturbation = -u_c
sys_cl = ss(Acl, Br, C, [0; 0]);
end
