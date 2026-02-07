% given checkpoints for different smax, lambda; plot the result in a heat map
% y axis is lambda value, x axis is the smax value, the value plotted is || q_PDE - q_FWD|| 
% where what we desire is for that value to be small as possible
close all; clear; clc;

% FP_BASE_CKP = "ckp/2link_batch_v2/";
% FP_FOLDER = "ckp/2link_batch_v2/*.mat";

% FP_BASE_CKP = "ckp/3link_batch_v2/";
% FP_FOLDER = "ckp/3link_batch_v2/*.mat";

FP_BASE_CKP = "ckp/3link_batch_pino_v1/"
FP_FOLDER = "ckp/3link_batch_pino_v1/*.mat"

% FP_BASE_CKP = "ckp/4link_batch_analytic_v1/"
% FP_FOLDER = "ckp/4link_batch_analytic_v1/*.mat"

FP_BASE = "/home/cesarch/repos/AGHF";

fns = dir(FP_FOLDER);
% urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/dpend_v5.urdf";
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/triple_pend_v1.urdf";
% urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/4link_pend_v1.urdf";


model = create_model_from_urdf(urdf_filename);


data = [];
sel_mode = "analytic";

for ii = 1 : length(fns)
    fprintf("Progress: %d / %d \n", ii, length(fns));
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
    pde_ic_ = [];
    sol = res.sol;

    aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, pde_ic_);
    aghf.init_analytic(model);
    [Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = aghf.get_result_Y(sol);
    X_sol = X_sol.';
    [t, X_ode] = aghf.get_fwd_dyn(sel_mode, Y_sol);
    fro_pos = norm(X_sol(:, 1 : NB) - X_ode(:, 1 : NB), 'fro');
    data(ii).smax = smax;
    data(ii).fro_pos = fro_pos;
    data(ii).lambda = lambda;
    data(ii).elapsed_time = res.elapsed_time/60; % RESULTS IN mins
end

%% make the plot
plot_heatmap(data, "smax", "lambda", "fro_pos", 1)
plot_heatmap(data, "smax", "lambda", "elapsed_time", 2)

%%

% fp = string(fns(ii).folder) + "/" + "symbolic_smax=100_lambda=1000";
fp = string(FP_BASE_CKP) + "/" + "pino_smax=10_lambda=50000"
loaded_struct = load(fp);
res = loaded_struct.x;

f_plot = makefuns_plot();
[Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = f_plot.get_result_Y(res);
% [t, X_ode] = aghf.get_fwd_dyn(obj, sel_mode, Y_sol)
[t, X_ode] = aghf.get_fwd_dyn(sel_mode, Y_sol);

f_plot.plot_trajectory(Y_sol, X_ode, [], [], 1, 1, res, []);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 2, 2, res, []);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 3, 3, res, []);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 4, 4, res, []);

%%
NB = 3;
Nact = 3;
T = 1.0;
Y0 = [pi/2 0 pi/2 0 0 0 0 0 0]'; %initial value
Yf = [0 -pi/2 0 -pi/2 0 0 0 0 0]'; %final value
N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
mass = 1;
l = 1;
folder_sym = 'sym_generated';
tol_pde = 1e-2;
mass_fn = 'D_3link_Ac_sg';
cor_fn = 'C_3link_Ac_sg';   
gravity_fn = 'G_3link_Ac_sg';
partial_lagr_fn = 'dL_dy_3link_arm';
smax = 100;
lambda = 10000;

aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, @pde_ic);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
res = aghf.get_res("symbolic");

%%
NB = 3;
Nact = 3;
T = 1.0;
Y0 = [pi/2 0 0 0 0 0 0 0 0]'; %initial value
Yf = [pi/2 0 0.1 0.0 0 0 0 0 0]'; %final value
N = 2000; % grids of x vs t (time)
Ns = 2000; % grids of x vs s (evolution of curve)
mass = 1;
l = 1;
folder_sym = 'sym_generated';
tol_pde = 1e-6;
mass_fn = 'D_3link_Ac_sg';
cor_fn = 'C_3link_Ac_sg';   
gravity_fn = 'G_3link_Ac_sg';
partial_lagr_fn = 'dL_dy_3link_arm';
smax = 10;
lambda = 100;

aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, @pde_ic);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
dbstop if warning;
dbstop if error;
res = aghf.get_res("symbolic");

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

function xt_0 = pde_ic(t, X0, Xf, T)
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(4) = X0(4) + sin(pi*(t/T));
    xt_0(5) = X0(5) + sin(pi*(t/T));
    xt_0(6) = X0(6) + sin(pi*(t/T)); 
end














