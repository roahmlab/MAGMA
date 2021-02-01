close all; 
clear; 
clc;

addpath('../urdfs/pendulums')
% addpath('/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs')
addpath('/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs')
addpath('/home/cesarch/repos/AGHF/aghf_c/urdf_aghf/n_link/sym_generated')

%% general parameters
NUM_TRIALS = 100;

%% data for trials
fp_data = "../configs/random_config_pendulumns.mat";
data_trials = load(fp_data);
start_all = data_trials.startAll(:, 1 : NUM_TRIALS);
goal_all = data_trials.goalAll(:, 1 : NUM_TRIALS);
%% parameters for pdepe
k = 100;
s_max = 10;
N = 5;
T = 2.0;
t_grids = 1e2;
s_grids = 1e3;
abs_tol = 1e-10;
rel_tol = 1e-10;
max_links = 5;

% first the symbolic version
for NB = 3 : max_links
    for ii = 1 : NUM_TRIALS
        fprintf("#links: %f, idx_trial: %f \n", NB, ii);
        x0 = zeros(2*NB, 1);
        x0(1) = -pi/2;
        % x0(1 : NB) = start_all(1 : NB, ii);
        xf = zeros(2*NB, 1);
        xf(1) = pi/2;
        % xf(1 : NB) = goal_all(1 : NB, ii);

        % solve symbolic
        % [res_sym, t_solve_sym, t_stack_sym] = run_main_sym(k, x0, xf, T, s_max, ...
        %     t_grids, s_grids, abs_tol, rel_tol, NB);
        % fprintf("symbolic t solve %f\n", t_solve_sym);

        % solve pino
        fp_urdf = which( sprintf('pen-%d.urdf', NB) );
        [res_pino, t_solve_pino, t_stack_pino] = run_main_pino(k, x0, xf, T, s_max, t_grids, s_grids, abs_tol, rel_tol, fp_urdf);
        fprintf("analytic t solve %f\n", t_solve_pino);
        % store results
        % save(['sym_res/storage_sym_link_', num2str(NB), '_trail_', num2str(ii), '.mat'], 'ii', 'x0', 'xf', 'res_sym', 't_solve_sym', 't_stack_sym', 'k', 's_max', 'N', 'T', 't_grids', 's_grids', 'abs_tol', 'rel_tol');
        % save(['storage_pino', num2str(NB), '_trail', num2str(ii), '.mat'], 'x0', 'xf', 'res_pino', 't_solve_pino', 't_stack_pino', 'k', 's_max', 'N', 'T', 't_grids', 's_grids', 'abs_tol', 'rel_tol');
    end
end















