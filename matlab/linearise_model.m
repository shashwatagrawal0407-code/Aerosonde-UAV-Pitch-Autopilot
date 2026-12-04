function [A, B] = linearise_model(x0, u0, P)
%LINEARISE_MODEL  Central-difference Jacobians about the trim point.
%   States [u w q theta] (altitude is dropped: it does not feed back into
%   the other states). Inputs [delta_e delta_t].
n = 4; m = 2;
A = zeros(n); B = zeros(n, m);
for i = 1:n
    h = 1e-6 * max(1, abs(x0(i)));
    dx = zeros(5,1); dx(i) = h;
    fp = aerosonde_long_dynamics(x0+dx, u0, P, 0);
    fm = aerosonde_long_dynamics(x0-dx, u0, P, 0);
    A(:,i) = (fp(1:n) - fm(1:n)) / (2*h);
end
for i = 1:m
    h = 1e-6 * max(1, abs(u0(i)));
    du = zeros(m,1); du(i) = h;
    fp = aerosonde_long_dynamics(x0, u0+du, P, 0);
    fm = aerosonde_long_dynamics(x0, u0-du, P, 0);
    B(:,i) = (fp(1:n) - fm(1:n)) / (2*h);
end
end
