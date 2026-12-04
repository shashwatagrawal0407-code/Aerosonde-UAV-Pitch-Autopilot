%% TUNE_GAINS  Grid search used to pick the gains in controller_gains.m
% Aerosonde UAV pitch autopilot - Shashwat Agrawal
%
% Requirements for a 10 deg pitch step on the linear model:
%   2 % settling time under 5 s, overshoot under 5 %,
% and, with a 50 ms servo lag plus 20 ms delay added at the elevator:
%   phase margin of at least 45 deg and gain margin of at least 6 dB.
% Candidates that pass are listed fastest first.

close all;
[P, x0, u0, A, B, K0] = setup_project();
s = tf('s');
[num, den] = padecoef(0.02, 3);
act = tf(num, den) / (0.05*s + 1);
t = (0:0.002:30)';

Kp_set = [1 1.5 2 2.5 3 3.5];
Ki_set = [1 2 3 4 5 6];
Kq_set = [0.1 0.15 0.2 0.3];
rows = [];
for Kp = Kp_set
  for Ki = Ki_set
    for Kq = Kq_set
      K.Kp = Kp; K.Ki = Ki; K.Kq = Kq;
      [sys_cl, Acl] = closed_loop_ss(A, B, K);
      if any(real(eig(Acl)) >= 0), continue; end
      y = step(sys_cl, t);
      S = step_metrics(t, y(:,1), 1);
      [Gm, Pm] = margin(minreal(loop_at_elevator(A, B, K) * act, 1e-6));
      if S.SettlingTime < 5 && S.Overshoot < 5 && Pm >= 45 && 20*log10(Gm) >= 6
        rows(end+1, :) = [Kp Ki Kq S.SettlingTime S.Overshoot S.RiseTime Pm 20*log10(Gm)]; %#ok<AGROW>
      end
    end
  end
end
rows = sortrows(rows, 4);
fprintf('\n%5s %5s %5s %8s %8s %8s %8s %8s\n', 'Kp', 'Ki', 'Kq', 'ts (s)', 'OS (%)', 'tr (s)', 'PM*', 'GM* dB');
fprintf('%5.1f %5.1f %5.2f %8.2f %8.2f %8.2f %8.1f %8.1f\n', rows');
fprintf('* with 50 ms servo lag and 20 ms delay\n');

% Pick: among the passing sets with at least 10 dB of gain margin, take the
% one with the lowest overshoot. That keeps the most robustness to servo
% lag without giving up much speed.
ok = rows(rows(:,8) >= 10, :);
[~, i] = min(ok(:,5));
fprintf('\nChosen: Kp = %.1f, Ki = %.1f, Kq = %.2f\n', ok(i,1), ok(i,2), ok(i,3));
