%% S1  Trim, linear model and open-loop modes
% Aerosonde UAV pitch autopilot - Shashwat Agrawal

close all;
[P, x0, u0, A, B, K] = setup_project();

fprintf('\n=== Trim at Va = %.0f m/s, level flight ===\n', P.Va_trim);
fprintf('alpha = theta = %.3f deg\n', rad2deg(x0(4)));
fprintf('elevator      = %.3f deg\n', rad2deg(u0(1)));
fprintf('throttle      = %.3f\n', u0(2));

fprintf('\n=== Linear model, x = [u w q theta], u = [delta_e delta_t] ===\n');
disp('A ='); disp(A);
disp('B ='); disp(B);

lam = eig(A);
fprintf('\n=== Open-loop modes ===\n');
fprintf('%-14s %-22s %8s %8s %9s\n', 'mode', 'eigenvalue', 'wn', 'zeta', 'period');
[~, idx] = sort(abs(lam), 'descend');
lam = lam(idx);
names = {'short period', 'short period', 'phugoid', 'phugoid'};
for i = [1 3]
    l = lam(i);
    fprintf('%-14s %7.4f +/- %7.4fi %8.3f %8.3f %8.2f s\n', names{i}, ...
        real(l), abs(imag(l)), abs(l), -real(l)/abs(l), 2*pi/abs(imag(l)));
end
if all(real(lam) < 0)
    disp('All open-loop poles are in the left half plane: the airframe is stable.');
else
    disp('At least one open-loop pole is unstable.');
end

% Pole map
f1 = figure('visible', 'off');
plot(real(lam), imag(lam), 'x', 'MarkerSize', 10, 'LineWidth', 1.5); hold on;
plot([0 0], [-12 12], 'k:');
grid on; xlabel('Real (1/s)'); ylabel('Imaginary (rad/s)');
title('Open-loop poles, Aerosonde at 25 m/s');
text(real(lam(1))+0.2, imag(lam(1)), ' short period');
text(real(lam(3))-1.2, abs(imag(lam(3)))+1.2, 'phugoid');
xlim([-6 1]);
save_fig(f1, 'open_loop_poles');

% Response to a 1 s, -2 deg elevator pulse (nose-up), linear model
t = (0:0.01:60)';
de = zeros(size(t)); de(t >= 1 & t < 2) = deg2rad(-2);
G = ss(A, B(:,1), eye(4), zeros(4,1));
y = lsim(G, de, t);
f2 = figure('visible', 'off');
subplot(3,1,1); plot(t, rad2deg(y(:,4))); grid on; ylabel('\theta (deg)');
title('Open-loop response to a 1 s, 2 deg nose-up elevator pulse');
subplot(3,1,2); plot(t, rad2deg(y(:,3))); grid on; ylabel('q (deg/s)');
subplot(3,1,3); plot(t, y(:,1)); grid on; ylabel('\Delta u (m/s)'); xlabel('time (s)');
save_fig(f2, 'open_loop_pulse');
