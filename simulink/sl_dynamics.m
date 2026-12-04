function xdot = sl_dynamics(in)
%SL_DYNAMICS  Wrapper for the Interpreted MATLAB Function block.
%   in = [x (5); delta_e; delta_t; wind_down]
persistent P
if isempty(P), P = aerosonde_params(); end
xdot = aerosonde_long_dynamics(in(1:5), in(6:7), P, in(8));
end
