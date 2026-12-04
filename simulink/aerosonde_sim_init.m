%AEROSONDE_SIM_INIT  Put the model data in the base workspace for Simulink.
%   Called automatically by the model's InitFcn callback.
addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'matlab'));
P  = aerosonde_params();
[x0, u0] = trim_aerosonde(P);
K  = controller_gains();
theta_step = deg2rad(5);     % pitch command held from t = 2 s to 20 s
gust_peak  = 3;              % peak updraft [m/s], 1-cosine from 30 s to 32 s
