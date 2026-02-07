clear all;
close all;
clc;

addpath("cheb_helper_functions/");
addpath("triple_pendulum_symbolic/triple_pendulum_dynamics/");
addpath("aghf_fn/");
addpath("extract_controls/");
addpath("sym_dynamics_pendulum/");

%% parallel stuff
num_workers = 16;
% Create a parallel pool (if not already open)
if isempty(gcp('nocreate'))
    parpool(num_workers);
end

%% create folder
folder = '3p_grid_search_storage';
if ~exist(folder, 'dir')
    mkdir(folder);
end
%% Runs the AGHF for the triple pendulum for multiple values

NB = 3;
x0 = [-pi/2; 0; 0; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [ pi/2; 0; 0; 0; 0; 0];
base_title = 'triple-pendulum-grid_search-line-IC';

s_max_vec = [0.1, 1, 1e2, 1e3, 1e4, 1e5];
K_vec = [1e3 1e4 1e5 1e6 1e7 1e8 1e10 1e11];
N_vec = [5, 10, 11, 15, 20, 25, 30];
abs_tol_vec = [1e-4  1e-7 1e-10 1e-15];
rel_tol_vec = [1e-4 1e-7 1e-10 1e-15];

% s_max_vec = [100, 1, 5];
% K_vec = [1e6, 1e10];
% N_vec = [11, 15];
% abs_tol_vec = [1e-4, 1e-10];
% rel_tol_vec = [1e-4, 1e-10];

% s_max_vec = [100];
% K_vec = [1e10];
% N_vec = [11];
% abs_tol_vec = [1e-10];
% rel_tol_vec = [1e-10];

[s_g, k_g, N_g, abs_g, rel_g] = ndgrid(s_max_vec, K_vec, N_vec, abs_tol_vec, rel_tol_vec);
parameters_matrix = [s_g(:), k_g(:), N_g(:), abs_g(:), rel_g(:)];
fprintf("Number of trials %d ", size(parameters_matrix, 1));



% for ii = 1 : size(parameters_matrix, 1)
parfor ii = 1 : size(parameters_matrix, 1)
    values = parameters_matrix(ii, :);
    s_max = values(1);
    K = values(2);
    N = values(3);
    abs_tol = values(4);
    rel_tol = values(5);
    [tau, sol, t_solve] = run_3p_grid_search(NB, x0, xf, s_max, K, N, ...
        abs_tol, rel_tol);
    result = struct();
    result.NB = 3;
    result.x0 = x0;
    result.s_max = s_max;
    result.K = K;
    result.N = N;
    result.abs_tol = abs_tol;
    result.rel_tol = rel_tol;
    result.tau = tau;
    result.sol = sol;
    result.t_solve = t_solve;
    time_stamp = datestr(datetime('now'), 'yyyy-mm-dd_HH-MM-SS');
    result.time_stamp = time_stamp;
    result.base_title = base_title;

    % Now store X_t, Xd_t, actional_vector, norm_cout_vector
    [X_t, Xd_t, actional_vector, norm_cout_vector] = run_3p_output_gs(NB, x0, xf, N, sol, rel_tol, ...
        abs_tol, K, tau);
    result.X_t = X_t;
    result.Xd_t = Xd_t;
    result.actional_vector = actional_vector;
    result.norm_cout_vector = norm_cout_vector;

    fn = sprintf('%s_smax=%d_k=%d_N=%d_abstol=%s_reltol=%s.mat', ...
        base_title, s_max, K, N, num2str(abs_tol), num2str(rel_tol));
    fp = fullfile(folder, fn);
    parsave(fp, result)
end

% Delete the parallel pool
delete(gcp('nocreate'));

function parsave(fp, x)
    save(fp, "x");
end














