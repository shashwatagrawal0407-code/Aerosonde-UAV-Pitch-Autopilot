function [P, x0, u0, A, B, K] = setup_project()
%SETUP_PROJECT  Load data, trim, linearise and fetch gains in one call.
if exist('OCTAVE_VERSION', 'builtin')
    pkg load control
end
P = aerosonde_params();
[x0, u0] = trim_aerosonde(P);
[A, B] = linearise_model(x0, u0, P);
K = controller_gains();
end
