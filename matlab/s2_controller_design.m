%% S2  Controller design checks: closed-loop poles, root locus, margins
% Aerosonde UAV pitch autopilot - Shashwat Agrawal

close all;
[P, x0, u0, A, B, K] = setup_project();

fprintf('\n=== Gains ===\nKp = %.2f, Ki = %.2f, Kq = %.2f\n', K.Kp, K.Ki, K.Kq);

% 1) Stability proof: closed-loop eigenvalues
[sys_cl, Acl] = closed_loop_ss(A, B, K);
p = eig(Acl);
fprintf('\n=== Closed-loop poles ===\n');
for i = 1:numel(p)
    fprintf('  %8.4f %+8.4fi   (wn = %6.3f, zeta = %5.3f)\n', real(p(i)), imag(p(i)), ...
        abs(p(i)), -real(p(i))/abs(p(i)));
end
if all(real(p) < 0)
    fprintf('All %d closed-loop poles have negative real parts: closed loop is stable.\n', numel(p));
else
    error('Closed loop is unstable.');
end

% 2) Root locus: scale all three gains together by k
kk = logspace(-2, 1, 400);
R = zeros(numel(p), numel(kk));
for j = 1:numel(kk)
    Ks = K; Ks.Kp = kk(j)*K.Kp; Ks.Ki = kk(j)*K.Ki; Ks.Kq = kk(j)*K.Kq;
    [~, Aj] = closed_loop_ss(A, B, Ks);
    R(:,j) = eig(Aj);
end
f1 = figure('visible', 'off');
h1 = plot(real(R(:)), imag(R(:)), 'b.', 'MarkerSize', 3); hold on;
h2 = plot(real(eig(A)), imag(eig(A)), 'kx', 'MarkerSize', 10, 'LineWidth', 1.5);
h3 = plot(real(p), imag(p), 'rs', 'MarkerSize', 8, 'LineWidth', 1.5);
plot([0 0], [-20 20], 'k:');
grid on; xlim([-15 1]); ylim([-20 20]);
xlabel('Real (1/s)'); ylabel('Imaginary (rad/s)');
title('Closed-loop poles as all gains are scaled from 0.01x to 10x');
legend([h1 h2(1) h3(1)], 'locus', 'open-loop poles', 'design point (1x)', 'location', 'southwest');
save_fig(f1, 'root_locus');

% 3) Margins with the loop broken at the elevator
L = loop_at_elevator(A, B, K);
[Gm, Pm, Wpc, Wgc] = margin(L);
fprintf('\n=== Loop broken at the elevator ===\n');
if isinf(Gm)
    fprintf('Gain margin    : infinite (phase never reaches -180 deg)\n');
else
    fprintf('Gain margin    : %.2f dB at %.2f rad/s\n', 20*log10(Gm), Wpc);
end
fprintf('Phase margin   : %.1f deg at %.2f rad/s\n', Pm, Wgc);
fprintf('Delay margin   : %.0f ms\n', 1000*deg2rad(Pm)/Wgc);

w = logspace(-2, 3, 2000);
[mag, ph] = bode(L, w);
mag = squeeze(mag); ph = squeeze(ph);
f2 = figure('visible', 'off');
subplot(2,1,1); semilogx(w, 20*log10(mag)); grid on; hold on;
semilogx(w, zeros(size(w)), 'k:'); ylabel('Magnitude (dB)');
title(sprintf('Loop at the elevator: PM = %.1f deg at %.1f rad/s, GM = infinite', Pm, Wgc));
subplot(2,1,2); semilogx(w, ph); grid on; hold on;
semilogx(w, -180*ones(size(w)), 'k:'); ylabel('Phase (deg)'); xlabel('Frequency (rad/s)');
save_fig(f2, 'bode_loop_at_elevator');

% 4) Nyquist plot of the same loop
H = squeeze(freqresp(L, w));
f3 = figure('visible', 'off');
plot(real(H), imag(H), 'b', real(H), -imag(H), 'b--'); hold on;
plot(-1, 0, 'r+', 'MarkerSize', 12, 'LineWidth', 2);
th = linspace(0, 2*pi, 200); plot(cos(th)-1, sin(th), 'r:');
grid on; axis equal; xlim([-4 2]); ylim([-4 4]);
xlabel('Real'); ylabel('Imaginary');
title('Nyquist plot, loop at the elevator (unit circle round -1 shown)');
save_fig(f3, 'nyquist_loop_at_elevator');
fprintf('Minimum distance from -1: %.3f\n', min(abs(1 + H)));
