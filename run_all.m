%% RUN_ALL  Rebuild every number and figure in the report.
% Run from the repository root. Text output goes to results/results.txt and
% figures to results/*.png.

clear; close all; clc;
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'matlab'));
if ~exist(fullfile(root, 'results'), 'dir'), mkdir(fullfile(root, 'results')); end
logfile = fullfile(root, 'results', 'results.txt');
if exist(logfile, 'file'), delete(logfile); end
diary(logfile);

fprintf('\n######## s1_open_loop_analysis ########\n');      s1_open_loop_analysis;
fprintf('\n######## s2_controller_design ########\n');       s2_controller_design;
fprintf('\n######## s3_closed_loop_performance ########\n'); s3_closed_loop_performance;
fprintf('\n######## s4_nonlinear_simulation ########\n');    s4_nonlinear_simulation;
fprintf('\n######## s5_robustness ########\n');             s5_robustness;
fprintf('\n######## tune_gains ########\n');               tune_gains;

diary off;
close all;
fprintf('\nDone. Numbers in results/results.txt, figures in results/.\n');
