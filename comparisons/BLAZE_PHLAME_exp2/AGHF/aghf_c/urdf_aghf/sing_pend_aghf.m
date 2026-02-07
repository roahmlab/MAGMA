clc; clear; close all;

FP_BASE = "/home/cesarramos/repos/AGHF";

s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/single_pend_v1.urdf";

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

n = model.NB;
m_dim = n; % I assumed this
B = eye(n, m_dim);

Y0 = [pi/2; zeros(n-1, 1); zeros(n, 1); zeros(m_dim, 1)];
% Yf = [0.0; -pi/2; zeros(n-2, 1); zeros(n, 1); zeros(m_dim, 1)];
Yf = [0; 0; 0];
%% get matrices
q = sym('q', [n, 1]);
qd = sym('qd', [n, 1]);
[M, C, dMdq, dCdx] = differentiate_FDcrb(model, q, qd);
M
C
%%
T = 1.0;
N = 199;
Ns = 200;
smax = 100;
lambda = 5000;

tstack = linspace(0,T,N);          
s = [0 logspace(-4, log10(smax), Ns-1)];
G = eye(2*n+m_dim, 2*n+m_dim);
G(1:2*n, 1:2*n) = G(1:2*n, 1:2*n) * lambda;

opts = odeset('AbsTol',1e-2);
m = 0;

tic
sol = pdepe(m, ...
    @(t, s, y, DyDt) s_aghf.func_pde(t, s, y, DyDt, G, model, n, m_dim, B), ...
    @(t) func_ic(t, Y0, Yf, T), ...
    @(tl, xl, tr, xr, s) s_aghf.func_bc(tl, xl, tr, xr, s, Y0, Yf), ...
    tstack, s,opts);
elapsed_time = toc;
elapsed_time

%% make res struct
res = struct("Y0", Y0, "Yf", Yf, "T", T, "N", N, "Ns", Ns, ...
    "lambda", lambda, "smax", smax, "de_opts", opts,...
    "m", m, "n", n, "m_dim", m_dim, "tstack", tstack, "G", G,...
    "B", B, "model", model, "sol", sol);


%% Extracting out inputs and forward simulating dynamics
% extract results
[Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = s_plot.get_result_Y(res);
% forward simulate
[t_ode, X_ode] = s_plot.get_fwd_dyn(@s_aghf.ode_func, res, Y_sol, Yd_sol);

% plotting
fig_num = 1;
idx_1 = 1;
idx_2 = 2;
s_plot.plot_ini_end_curve(res, [], idx_1, idx_2, fig_num);


%% plotting trajectory of single state over time pde vs forward simulation
fig_num = 3;
idx_state = 1;
s_plot.plot_trajectory(Y_sol, X_ode, [], [], idx_state, fig_num, res, []);

fig_num = 4;
idx_state = 2;
s_plot.plot_trajectory(Y_sol, X_ode, [], [], idx_state, fig_num, res, []);



%% initial condition
function yt_0 = func_ic(t, Y0, Yf, T)
    yt_0 = Y0 + t * (Yf - Y0)/T; % straight line connecting initial point to end point

    % The following lines are hard-coded for the double pendulum
    yt_0(1) = Y0(1) + sin(pi*(t/T));
    % yt_0(2) = Y0(2) + sin(pi*(t/T));
    % yt_0(4) = Y0(4) + sin(pi*(t/T));
end

