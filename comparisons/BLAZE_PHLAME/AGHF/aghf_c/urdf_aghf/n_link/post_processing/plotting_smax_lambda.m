% given checkpoints for different smax, lambda; plot the result in a heat map
% y axis is lambda value, x axis is the smax value, the value plotted is || q_PDE - q_FWD|| 
% where what we desire is for that value to be small as possible
close all; clear; clc;

% FP_BASE_CKP = "ckp/2link_batch_v1/";
% FP_FOLDER = "ckp/2link_batch_v1/*.mat";

FP_BASE_CKP = "ckp/3link_batch_v1/";
FP_FOLDER = "ckp/3link_batch_v1/*.mat";

% FP_BASE_CKP = "ckp/2link_swingup_batch_v1/";
% FP_FOLDER = "ckp/2link_swingup_batch_v1/*.mat";

FP_BASE = "/home/cesarramos/repos/AGHF";

fns = dir(FP_FOLDER);
% urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/dpend_v5.urdf";
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/triple_pend_v1.urdf";

model = create_model_from_urdf(urdf_filename);

data = [];
sel_mode = "analytic";
% sel_mode = "analytic";

for ii = 1 : length(fns)
    fprintf("ii: %d \n", ii);
    fp = string(fns(ii).folder) + "/" + string(fns(ii).name);
    loaded_struct = load(fp);
    res = loaded_struct.x;
    smax = res.smax;
    lambda = res.lambda;
    NB = res.n;
    Nact = res.m_dim;
    T = res.T;
    Y0 = res.Y0;
    Yf = res.Yf;
    N = res.N;
    Ns = res.Ns;
    tol_pde = [];
    pde_ic = [];
    sol = res.sol;
    elapsed_time = res.elapsed_time;

    aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, pde_ic);
    aghf.init_analytic(model);
    [Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = aghf.get_result_Y(sol);
    X_sol = X_sol.';
    [t, X_ode] = aghf.get_fwd_dyn(sel_mode, Y_sol);
    fro_pos = norm(X_sol(:, 1 : NB) - X_ode(:, 1 : NB), 'fro');
    data(ii).smax = smax;
    data(ii).fro_pos = fro_pos;
    data(ii).lambda = lambda;
    data(ii).elapsed_time = elapsed_time;
end

%% make the plot
plot_heatmap(data, "smax", "lambda", "fro_pos", 1)
plot_heatmap(data, "smax", "lambda", "elapsed_time", 2)

%%
loaded = load('/home/cesarramos/repos/AGHF/aghf_c/urdf_aghf/n_link/ckp/3link_batch_v1/analytic_smax=10_lambda=50000.mat');
res = loaded.x;


f_plot = makefuns_plot();
[Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = f_plot.get_result_Y(res);
% [t, X_ode] = aghf.get_fwd_dyn(obj, sel_mode, Y_sol)
[t, X_ode] = aghf.get_fwd_dyn(sel_mode, Y_sol);

f_plot.plot_trajectory(Y_sol, X_ode, [], [], 1, 1, res, []);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 2, 2, res, []);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 3, 3, res, []);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 4, 4, res, []);
%% helper 
function plot_heatmap(data, x_name, y_name, c_name, fignum)
    x_values = [];
    y_values = [];
    c_data = [];
    
    for ii = 1 : length(data)
        x_values(ii) = data(ii).(x_name);
        y_values(ii) = data(ii).(y_name);
        c_data(ii) = data(ii).(c_name);
    end

    % Create a table
    T = table(x_values', y_values', c_data', 'VariableNames', [x_name, y_name, c_name]);
    % Get unique x and y values
    unique_x = unique(T.(x_name));
    unique_y = unique(T.(y_name));
    % Create a matrix based on unique x and y values
    matrix = NaN(numel(unique_y), numel(unique_x));
    % Populate the matrix with corresponding 'C' values
    for i = 1:numel(T.(x_name))
        x_idx = find(unique_x == T.(x_name)(i));
        y_idx = find(unique_y == T.(y_name)(i));
        matrix(y_idx, x_idx) = T.(c_name)(i);
    end
    
    figure(fignum)
    % Create the heatmap
    heatmap(unique_x, unique_y, matrix);

    % Add labels and title
    xlabel(x_name);
    ylabel(y_name);
    title(c_name);
    % Adjust the colorbar
    colorbar;
end





















