%COMPARE_WITH_MATLAB  Check the Simulink model against the MATLAB simulation.
%   Runs pitch_autopilot.slx and s4's RK4 simulation with the same inputs
%   and prints the largest difference in pitch angle.
here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(here, '..', 'matlab'));
aerosonde_sim_init;
out_sl = sim('pitch_autopilot');
th_sl = out_sl.theta_log;                    % pitch change from trim [rad]

t = 0:0.002:40;
cmd = x0(4) * ones(size(t));
cmd(t >= 2 & t < 20) = x0(4) + theta_step;
g = (t >= 30) & (t < 32);
wind = zeros(size(t));
wind(g) = -gust_peak * 0.5 * (1 - cos(pi*(t(g) - 30)));
out_m = simulate_nonlinear(P, x0, u0, K, t, cmd, wind);
th_m = out_m.x(4,:) - x0(4);

th_sl_i = interp1(th_sl.Time, squeeze(th_sl.Data), t);
fprintf('Largest pitch difference, Simulink vs MATLAB: %.4f deg\n', ...
    rad2deg(max(abs(th_sl_i - th_m))));
figure;
plot(t, rad2deg(th_m), 'b', t, rad2deg(th_sl_i), 'r--'); grid on;
xlabel('time (s)'); ylabel('\Delta\theta (deg)');
legend('MATLAB (RK4)', 'Simulink (ode4)', 'location', 'northeast');
title('Simulink model against the MATLAB simulation');
