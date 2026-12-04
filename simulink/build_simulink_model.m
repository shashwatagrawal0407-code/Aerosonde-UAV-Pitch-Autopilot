%BUILD_SIMULINK_MODEL  Create pitch_autopilot.slx from scratch.
%   Builds the same loop that the MATLAB scripts analyse: nonlinear
%   Aerosonde longitudinal dynamics, pitch damper (Kq), proportional pitch
%   feedback (Kp), integral of pitch error (Ki), sign flip to elevator
%   convention, trim offset and +/-25 deg elevator limit. The inputs match
%   s4_nonlinear_simulation.m: a 5 deg pitch command from 2 s to 20 s and a
%   3 m/s 1-cosine updraft from 30 s to 32 s.
%
%   Run from the simulink folder:  build_simulink_model

here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(here, '..', 'matlab'));
aerosonde_sim_init;

mdl = 'pitch_autopilot';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(fullfile(here, [mdl '.slx']), 'file'), delete(fullfile(here, [mdl '.slx'])); end
new_system(mdl);
set_param(mdl, 'Solver', 'ode4', 'FixedStep', '0.002', 'StopTime', '40', ...
    'InitFcn', 'aerosonde_sim_init');

b = @(name) [mdl '/' name];
pos = @(x, y, w, h) [x y x+w y+h];

% Command path (left to right along the top)
add_block('simulink/Sources/Clock', b('clock'), 'Position', pos(20, 92, 30, 30));
add_block('simulink/User-Defined Functions/Fcn', b('theta_cmd'), ...
    'Expr', 'theta_step*(u(1)>=2)*(u(1)<20)', 'Position', pos(80, 90, 110, 34));
add_block('simulink/Math Operations/Sum', b('pitch_error'), 'Inputs', '+-', ...
    'IconShape', 'round', 'Position', pos(230, 97, 20, 20));
add_block('simulink/Continuous/Integrator', b('integral'), 'InitialCondition', '0', ...
    'Position', pos(290, 90, 35, 34));
add_block('simulink/Math Operations/Gain', b('Ki'), 'Gain', 'K.Ki', 'Position', pos(360, 90, 45, 34));
add_block('simulink/Math Operations/Sum', b('u_c'), 'Inputs', '+--', ...
    'IconShape', 'rectangular', 'Position', pos(450, 80, 30, 70));
add_block('simulink/Math Operations/Gain', b('nose_up_to_elevator'), 'Gain', '-1', ...
    'Position', pos(520, 98, 40, 34));
add_block('simulink/Sources/Constant', b('de_trim'), 'Value', 'u0(1)', 'Position', pos(560, 30, 60, 30));
add_block('simulink/Math Operations/Sum', b('add_trim'), 'Inputs', '++', ...
    'IconShape', 'round', 'Position', pos(640, 105, 20, 20));
add_block('simulink/Discontinuities/Saturation', b('elevator_limit'), ...
    'UpperLimit', 'P.delta_e_max', 'LowerLimit', '-P.delta_e_max', 'Position', pos(700, 98, 45, 34));

% Plant inputs
add_block('simulink/Sources/Constant', b('throttle_trim'), 'Value', 'u0(2)', 'Position', pos(690, 170, 60, 30));
add_block('simulink/Sources/Clock', b('gust_clock'), 'Position', pos(560, 232, 30, 30));
add_block('simulink/User-Defined Functions/Fcn', b('updraft'), ...
    'Expr', '-gust_peak*0.5*(1-cos(pi*(u(1)-30)))*(u(1)>=30)*(u(1)<32)', ...
    'Position', pos(620, 230, 150, 34));
add_block('simulink/Signal Routing/Mux', b('inputs'), 'Inputs', '4', 'Position', pos(810, 40, 8, 240));
add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', b('aircraft'), ...
    'MATLABFcn', 'sl_dynamics(u)', 'OutputDimensions', '5', 'Position', pos(860, 135, 120, 50));
add_block('simulink/Continuous/Integrator', b('states'), 'InitialCondition', 'x0', ...
    'Position', pos(1020, 143, 35, 34));

% Feedback path (right to left along the bottom)
add_block('simulink/Math Operations/Gain', b('pick_theta'), 'Gain', '[0 0 0 1 0]', ...
    'Multiplication', 'Matrix(K*u)', 'Orientation', 'left', 'Position', pos(960, 320, 70, 34));
add_block('simulink/Sources/Constant', b('theta_trim'), 'Value', 'x0(4)', ...
    'Orientation', 'left', 'Position', pos(880, 380, 50, 30));
add_block('simulink/Math Operations/Sum', b('delta_theta'), 'Inputs', '+-', ...
    'IconShape', 'round', 'Orientation', 'left', 'Position', pos(820, 327, 20, 20));
add_block('simulink/Math Operations/Gain', b('Kp'), 'Gain', 'K.Kp', ...
    'Orientation', 'left', 'Position', pos(560, 320, 45, 34));
add_block('simulink/Math Operations/Gain', b('pick_q'), 'Gain', '[0 0 1 0 0]', ...
    'Multiplication', 'Matrix(K*u)', 'Orientation', 'left', 'Position', pos(960, 450, 70, 34));
add_block('simulink/Math Operations/Gain', b('Kq'), 'Gain', 'K.Kq', ...
    'Orientation', 'left', 'Position', pos(560, 450, 45, 34));

% Outputs
add_block('simulink/Sinks/Scope', b('theta_scope'), 'Position', pos(700, 520, 35, 35));
add_block('simulink/Sinks/To Workspace', b('log_theta'), 'VariableName', 'theta_log', ...
    'SaveFormat', 'Timeseries', 'Position', pos(780, 520, 90, 30));
add_block('simulink/Sinks/To Workspace', b('log_de'), 'VariableName', 'elevator_log', ...
    'SaveFormat', 'Timeseries', 'Position', pos(780, 580, 90, 30));

L = @(a, c) add_line(mdl, a, c, 'autorouting', 'on');
L('clock/1', 'theta_cmd/1');
L('theta_cmd/1', 'pitch_error/1');
L('pitch_error/1', 'integral/1');
L('integral/1', 'Ki/1');
L('Ki/1', 'u_c/1');
L('u_c/1', 'nose_up_to_elevator/1');
L('nose_up_to_elevator/1', 'add_trim/1');
L('de_trim/1', 'add_trim/2');
L('add_trim/1', 'elevator_limit/1');
L('elevator_limit/1', 'inputs/2');
L('throttle_trim/1', 'inputs/3');
L('gust_clock/1', 'updraft/1');
L('updraft/1', 'inputs/4');
L('inputs/1', 'aircraft/1');
L('aircraft/1', 'states/1');
L('states/1', 'inputs/1');
L('states/1', 'pick_theta/1');
L('states/1', 'pick_q/1');
L('pick_theta/1', 'delta_theta/1');
L('theta_trim/1', 'delta_theta/2');
L('delta_theta/1', 'Kp/1');
L('Kp/1', 'u_c/2');
L('delta_theta/1', 'pitch_error/2');
L('pick_q/1', 'Kq/1');
L('Kq/1', 'u_c/3');
L('delta_theta/1', 'theta_scope/1');
L('delta_theta/1', 'log_theta/1');
L('elevator_limit/1', 'log_de/1');

save_system(mdl, fullfile(here, [mdl '.slx']));
fprintf('Saved %s.slx. Run it with: sim(''%s'')\n', mdl, mdl);
