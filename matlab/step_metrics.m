function S = step_metrics(t, y, yfinal)
%STEP_METRICS  Rise time (10-90 %), 2 % settling time, overshoot, peak.
%   Written out by hand so it gives the same numbers in MATLAB and Octave.
if nargin < 3, yfinal = y(end); end
y = y(:); t = t(:);
i10 = find(y >= 0.1*yfinal, 1);
i90 = find(y >= 0.9*yfinal, 1);
S.RiseTime = t(i90) - t(i10);
outside = find(abs(y - yfinal) > 0.02*abs(yfinal));
if isempty(outside), S.SettlingTime = 0;
else, S.SettlingTime = t(min(outside(end)+1, numel(t))); end
[pk, ip] = max(y);
S.Peak = pk; S.PeakTime = t(ip);
S.Overshoot = max(0, 100*(pk - yfinal)/yfinal);
S.Final = yfinal;
end
