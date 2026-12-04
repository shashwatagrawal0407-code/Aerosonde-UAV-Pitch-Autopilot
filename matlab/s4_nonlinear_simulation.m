%% S4  Nonlinear simulation: pitch step, updraft gust, elevator limits
% Aerosonde UAV pitch autopilot - Shashwat Agrawal

close all;
[P, x0, u0, A, B, K] = setup_project();

t = 0:0.002:40;
% +5 deg pitch command at t = 2 s, back to trim at t = 20 s
theta_cmd = x0(4) * ones(size(t));
theta_cmd(t >= 2 & t < 20) = x0(4) + deg2rad(5);
% 1-cosine updraft of 3 m/s peak lasting 2 s, starting at t = 30 s
wind = zeros(size(t));
g = (t >= 30) & (t < 32);
wind(g) = -3 * 0.5 * (1 - cos(2*pi*(t(g) - 30)/2));

out = simulate_nonlinear(P, x0, u0, K, t, theta_cmd, wind);

% Linear prediction of the same pitch command (no gust), for comparison
sys_cl = closed_loop_ss(A, B, K);
y_lin = lsim(sys_cl, theta_cmd - x0(4), t);

th = rad2deg(out.x(4,:));
k1 = t >= 2 & t < 20;
S = step_metrics(t(k1) - 2, th(k1) - rad2deg(x0(4)), 5);
fprintf('\n=== Nonlinear model, +5 deg step at t = 2 s ===\n');
fprintf('Rise time %.2f s, settling time %.2f s, overshoot %.2f %%\n', ...
    S.RiseTime, S.SettlingTime, S.Overshoot);
fprintf('Largest gap to the linear model during the step: %.3f deg\n', ...
    max(abs(th(k1) - rad2deg(x0(4) + y_lin(k1,1)'))));
kg = t >= 30;
fprintf('\n=== 3 m/s updraft at t = 30 s ===\n');
fprintf('Peak pitch deviation : %.2f deg\n', max(abs(th(kg) - rad2deg(x0(4)))));
fprintf('Peak alpha           : %.2f deg (stall at %.1f deg)\n', ...
    rad2deg(max(out.alpha(kg))), rad2deg(P.alpha0));
last = find(abs(th(kg) - rad2deg(x0(4))) > 0.1, 1, 'last');
tg = t(kg);
fprintf('Back within 0.1 deg  : %.2f s after the gust starts\n', tg(last) - 30);
fprintf('\nElevator range used  : %.2f to %.2f deg (limit +/- %.0f deg)\n', ...
    rad2deg(min(out.delta_e)), rad2deg(max(out.delta_e)), rad2deg(P.delta_e_max));
fprintf('Airspeed range       : %.2f to %.2f m/s\n', min(out.Va), max(out.Va));

f = figure('visible', 'off', 'position', [100 100 700 800]);
subplot(4,1,1);
plot(t, rad2deg(theta_cmd), 'k--', t, th, 'b', t, rad2deg(x0(4)+y_lin(:,1)), 'r:');
grid on; ylabel('\theta (deg)');
legend('command', 'nonlinear', 'linear', 'location', 'northeast');
title('Nonlinear closed loop: 5 deg pitch step, then a 3 m/s updraft at 30 s');
subplot(4,1,2); plot(t, rad2deg(out.delta_e)); grid on; ylabel('\delta_e (deg)');
subplot(4,1,3); plot(t, out.Va); grid on; ylabel('V_a (m/s)');
subplot(4,1,4); plot(t, -wind); grid on; ylabel('updraft (m/s)'); xlabel('time (s)');
save_fig(f, 'nonlinear_step_and_gust');

% Saturation test: a 25 deg pull-up held for 8 s. At fixed throttle the
% aircraft bleeds speed and the elevator runs onto its stop. Run it with and without the anti-windup logic.
theta_big = x0(4) * ones(size(t));
theta_big(t >= 2 & t < 10) = x0(4) + deg2rad(25);
outA = simulate_nonlinear(P, x0, u0, K, t, theta_big, zeros(size(t)), true);
outB = simulate_nonlinear(P, x0, u0, K, t, theta_big, zeros(size(t)), false);
dt = t(2) - t(1);
fprintf('\n=== 25 deg pull-up for 8 s (elevator saturates) ===\n');
nm = {'with anti-windup', 'without anti-windup'};
oo = {outA, outB};
for i = 1:2
    o = oo{i}; th = rad2deg(o.x(4,:) - x0(4));
    kh = t >= 2 & t < 10;  kr = t >= 10;
    last = find(abs(th(kr)) > 0.2, 1, 'last'); tr = t(kr);
    fprintf('%-20s: %.2f s on the stop, pitch at end of hold %.2f deg, largest error after release %.2f deg, within 0.2 deg after %.2f s\n', ...
        nm{i}, sum(abs(o.delta_e) >= P.delta_e_max - 1e-9)*dt, th(find(kh,1,'last')), ...
        max(abs(th(kr))), tr(last) - 10);
end
fprintf('Lowest airspeed %.2f m/s, highest alpha %.2f deg\n', min(outA.Va), rad2deg(max(outA.alpha)));
f2 = figure('visible', 'off', 'position', [100 100 700 650]);
subplot(3,1,1);
plot(t, rad2deg(theta_big), 'k--', t, rad2deg(outA.x(4,:)), 'b', t, rad2deg(outB.x(4,:)), 'r');
grid on; ylabel('\theta (deg)'); xlim([0 30]);
legend('command', 'with anti-windup', 'without', 'location', 'northeast');
title('25 deg pull-up for 8 s, elevator limited to \pm25 deg');
subplot(3,1,2); plot(t, rad2deg(outA.delta_e), 'b', t, rad2deg(outB.delta_e), 'r');
grid on; ylabel('\delta_e (deg)'); xlim([0 30]);
subplot(3,1,3); plot(t, outA.Va, 'b', t, outB.Va, 'r'); grid on; xlim([0 30]);
ylabel('V_a (m/s)'); xlabel('time (s)');
save_fig(f2, 'nonlinear_saturation');
