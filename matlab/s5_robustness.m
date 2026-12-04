%% S5  Robustness: actuator lag, time delay, parameter error, airspeed
% Aerosonde UAV pitch autopilot - Shashwat Agrawal

close all;
[P, x0, u0, A, B, K] = setup_project();
s = tf('s');

% 1) Servo lag and computation delay added at the elevator
fprintf('\n=== Margins with unmodelled actuator effects ===\n');
fprintf('%-30s %10s %10s %12s\n', 'case', 'GM (dB)', 'PM (deg)', 'delay (ms)');
L0 = loop_at_elevator(A, B, K);
[num, den] = padecoef(0.02, 3);
cases = {'nominal', 1;
         'servo tau = 50 ms', 1/(0.05*s + 1);
         'servo 50 ms + 20 ms delay', tf(num, den)/(0.05*s + 1)};
for i = 1:size(cases, 1)
    L = minreal(L0 * cases{i,2}, 1e-6);
    [Gm, Pm, ~, Wgc] = margin(L);
    fprintf('%-30s %10.1f %10.1f %12.0f\n', cases{i,1}, 20*log10(Gm), Pm, 1000*deg2rad(Pm)/Wgc);
end

% 2) +/-30 % error in each pitching-moment derivative (all 8 corners)
fprintf('\n=== +/-30%% error in Cm_alpha, Cm_q, Cm_delta_e (8 corners) ===\n');
worst = -Inf; worst_pm = Inf;
for fa = [0.7 1.3]
  for fq = [0.7 1.3]
    for fe = [0.7 1.3]
      Pp = P;
      Pp.C_m_alpha   = fa*P.C_m_alpha;
      Pp.C_m_q       = fq*P.C_m_q;
      Pp.C_m_delta_e = fe*P.C_m_delta_e;
      [xp, up] = trim_aerosonde(Pp);
      [Ap, Bp] = linearise_model(xp, up, Pp);
      [~, Acl] = closed_loop_ss(Ap, Bp, K);
      worst = max(worst, max(real(eig(Acl))));
      [~, Pm] = margin(loop_at_elevator(Ap, Bp, K));
      worst_pm = min(worst_pm, Pm);
    end
  end
end
fprintf('Least stable closed-loop pole: %.4f (all stable: %d)\n', worst, worst < 0);
fprintf('Lowest phase margin          : %.1f deg\n', worst_pm);

% 3) Same gains, re-trimmed across the airspeed range
fprintf('\n=== Fixed gains across airspeed ===\n');
fprintf('%6s %10s %10s %10s %10s %10s\n', 'Va', 'alpha', 'de_trim', 'PM', 'ts (s)', 'OS (%)');
Vs = [18 20 25 30 35];
t = (0:0.001:30)';
for V = Vs
    [xv, uv] = trim_aerosonde(P, V);
    [Av, Bv] = linearise_model(xv, uv, P);
    [~, Pm] = margin(loop_at_elevator(Av, Bv, K));
    y = step(closed_loop_ss(Av, Bv, K), t);
    Sv = step_metrics(t, y(:,1), 1);
    fprintf('%6.0f %10.2f %10.2f %10.1f %10.2f %10.2f\n', V, rad2deg(xv(4)), ...
        rad2deg(uv(1)), Pm, Sv.SettlingTime, Sv.Overshoot);
end
