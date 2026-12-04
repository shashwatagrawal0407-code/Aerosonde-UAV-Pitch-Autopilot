%% S3  Linear closed-loop step response (10 deg pitch command)
% Aerosonde UAV pitch autopilot - Shashwat Agrawal

close all;
[P, x0, u0, A, B, K] = setup_project();
sys_cl = closed_loop_ss(A, B, K);

step_size = deg2rad(10);
t = (0:0.001:20)';
y = step(sys_cl, t) * step_size;
S = step_metrics(t, y(:,1), step_size);

fprintf('\n=== 10 deg pitch step, linear model ===\n');
fprintf('Rise time (10-90%%) : %.2f s\n', S.RiseTime);
fprintf('Settling time (2%%) : %.2f s\n', S.SettlingTime);
fprintf('Overshoot          : %.2f %%\n', S.Overshoot);
fprintf('Peak time          : %.2f s\n', S.PeakTime);
fprintf('Steady-state error : %.2e deg\n', rad2deg(step_size - y(end,1)));
fprintf('Peak elevator move : %.2f deg (from trim)\n', rad2deg(max(abs(y(:,2)))));

f = figure('visible', 'off');
subplot(2,1,1);
plot(t, rad2deg(y(:,1)), 'LineWidth', 1.2); hold on;
plot(t, 10*ones(size(t)), 'k--'); plot(t, 10.2*ones(size(t)), 'k:'); plot(t, 9.8*ones(size(t)), 'k:');
grid on; ylabel('\theta (deg)');
title(sprintf('10 deg pitch step: t_r = %.2f s, t_s = %.2f s, overshoot = %.1f %%', ...
    S.RiseTime, S.SettlingTime, S.Overshoot));
subplot(2,1,2);
plot(t, rad2deg(y(:,2)), 'LineWidth', 1.2); grid on;
ylabel('\Delta\delta_e (deg)'); xlabel('time (s)');
save_fig(f, 'closed_loop_step');
