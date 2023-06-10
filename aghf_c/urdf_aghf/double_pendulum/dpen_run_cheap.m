clc; clear; close all;

s_aghf = makefuns_aghf();
s_plot = makefuns_plot();
% urdf_filename = '/home/cesarch/repos/DRD/urdf/kinova.urdf';
% urdf_filename = '/home/cesarch/repos/DRD/urdf/3bars.urdf';
% urdf_filename = '/home/cesarch/repos/CesarCode/urdf_aghf/urdf/double_pend.urdf';
% urdf_filename = '/home/awdw/geo_roahm/CesarCode/urdf_aghf/urdf/double_pendulum_v2.urdf';
FP_BASE = "/home/cesarramos/repos/AGHF";
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/dpend_v5.urdf"; 

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% parameters of the sytem
n = model.NB;
m_dim = n; % I assumed this
B = eye(n, m_dim);

% Y0 = [-pi/2 + pi/2; zeros(n-1, 1); zeros(n, 1); zeros(m_dim, 1)];
% Yf = [0.0; -pi/2; zeros(n-2, 1); zeros(n, 1); zeros(m_dim, 1)];
Y0 = [pi/2 0 0 0 0 0]'; %initial value
% Y0(1:4) =  -Y0(1:4) + pi/2;
Yf = [0 -pi/2 0 0 0 0]'; %final value
% Yf(1:4) =  -Yf(1:4) + pi/2;

T = 1.0;
N = 200;
Ns = 200;
smax = 0.1;
lambda = 500;

tstack = linspace(0,T,N);          
s = [0 logspace(-4, log10(smax), Ns-1)];
G = eye(2*n+m_dim, 2*n+m_dim);
G(1:2*n, 1:2*n) = G(1:2*n, 1:2*n) * lambda;

% ode params and solve AGHF
% opts = odeset('AbsTol',1e-2);
opts = odeset('AbsTol',1e-2);
m = 0;

tic
profile on
sol = pdepe(m, ...
    @(t, s, y, DyDt) s_aghf.func_pde_ein(t, s, y, DyDt, G, model, n, m_dim, B), ...
    @(t) func_ic(t, Y0, Yf, T), ...
    @(tl, xl, tr, xr, s) s_aghf.func_bc(tl, xl, tr, xr, s, Y0, Yf), ...
    tstack, s,opts);
profile viewer
elapsed_time = toc;
elapsed_time


einsum
%% make res struct
res = struct("Y0", Y0, "Yf", Yf, "T", T, "N", N, "Ns", Ns, ...
    "lambda", lambda, "smax", smax, "de_opts", opts,...
    "m", m, "n", n, "m_dim", m_dim, "tstack", tstack, "G", G,...
    "B", B, "model", model, "sol", sol, "elapsed_time", ...
    elapsed_time);


%%
% save
% FP_CKP = '/home/awdw/geo_roahm/CesarCode/urdf_aghf/ckp_dpend/smax_1000_lambda_50000.mat';
% save(FP_CKP)
%% Extracting out inputs and forward simulating dynamics
% extract results
[Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = s_plot.get_result_Y(res);
% forward simulate
[t_ode, X_ode] = s_plot.get_fwd_dyn(@s_aghf.ode_func, res, Y_sol, Yd_sol);

% plotting
fig_num = 1;
idx_1 = 1;
idx_2 = 2;
s_plot.plot_ini_end_curve(res, [], idx_1, idx_2, fig_num)

fig_num = 2;
idx_1 = 3;
idx_2 = 4;
s_plot.plot_ini_end_curve(res, [], idx_1, idx_2, fig_num)

%% plotting trajectory of single state over time pde vs forward simulation
fig_num = 3;
idx_state = 1;
s_plot.plot_trajectory(Y_sol, X_ode, [], [], idx_state, fig_num, res, []);

fig_num = 4;
idx_state = 2;
s_plot.plot_trajectory(Y_sol, X_ode, [], [], idx_state, fig_num, res, []);


fig_num = 5;
idx_state = 3;
s_plot.plot_trajectory(Y_sol, X_ode, [], [], idx_state, fig_num, res, []);


fig_num = 6;
idx_state = 4;
s_plot.plot_trajectory(Y_sol, X_ode, [], [], idx_state, fig_num, res, []);

%% visualizing deformation
figure(2)                              
hf_sol = sol;
idx_1 = 1;
idx_2 = 2;

X = hf_sol(1, :, idx_1);
Y = hf_sol(1, :, idx_2);
h3 = plot(X,Y,'k','LineWidth',2);
grid ON;
title('2D configuration space curve');
xlabel('q1');
ylabel('q2');
hold on;
pause;

for i=1:Ns
    X=hf_sol(i,:,idx_1);h3.XDataSource='X';
    Y=hf_sol(i,:,idx_2);h3.YDataSource='Y';
    refreshdata(h3,'caller');
    drawnow;
    pause(0.05);
end

%%
figure(2)                              
hf_sol = sol;
idx_1 = 3;
idx_2 = 4;

X = hf_sol(1, :, idx_1);
Y = hf_sol(1, :, idx_2);
h3 = plot(X,Y,'k','LineWidth',2);
grid ON;
title('2D configuration space curve');
xlabel('q1');
ylabel('q2');
hold on;
pause;

for i=1:Ns
    X=hf_sol(i,:,idx_1);h3.XDataSource='X';
    Y=hf_sol(i,:,idx_2);h3.YDataSource='Y';
    refreshdata(h3,'caller');
    drawnow;
    pause(0.05);
end

%%
%%
% figure(12)
% plot(Y_sol(1, :), Y_sol(2, :))

% same as above but ugly
% Y_sol = zeros(2*n + m_dim, N);
% Yd_sol = zeros(2*n + m_dim, N);
% 
% for ii = 1 : (2*n + m_dim)
%     [qi, dqi] = pdeval(m, tstack, sol(end, :, ii), tstack);
%     Y_sol(ii, :) = qi';
%     Yd_sol(ii, :) = dqi'; 
% end
% 
% X_sol = Y_sol(1 : 2*n, :);
% Xd_sol = Yd_sol(1 : 2*n, :);
% U_sol = Y_sol(2*n+1 : end, :);
% Ud_sol = Yd_sol(2*n+1 : end, :);
% x0 = Y0(1 : 2*n);
% [t, X_ode] = ode15s(@(t, x) s_aghf.ode_func(t, x, U_sol, tstack, n, model, B), tstack, x0, opts);

%
% figure(2);
% hf_sol = sol;
% idx_1 = 5;
% idx_2 = 6;
% X = hf_sol(1, :, idx_1);
% Y = hf_sol(1, :, idx_2);
% plot(X,Y,'k','LineWidth',4);
% hold on;
% X_e = hf_sol(end, :, idx_1);
% Y_e = hf_sol(end, :, idx_2);
% plot(X_e,Y_e,'r','LineWidth',2);

%
% figure(3);
% plot(tstack, Y_sol(1, :), 'k'); hold on; plot(tstack, X_ode(:, 1), 'r');
% legend("solution from pde", "forward simulation");
%% helpers
function run_all(urdf_fp, Y0, Yf, T, N, Ns, lambda, smax, de_opts, m, fp_soln)
    % urdf_fp: str: urdf filepath
    % Y0: initial state [x0; u0], x0 from state space states, u0 controls
    % Yf: final state
    % T: final time for the simulation
    % N: number of samples for time
    % Ns: number of samples for s
    % lambda: float: controls penalization on dynamics violation
    % smax: float: maximum value for deformation of the curve
    % de_opts: ode/pde opts
    % m: parameter of pdepe, for aghf it will be 0
    
    % create the Matlab model in Roy Featherstone format
    model = create_model_from_urdf(urdf_filename);

    % parameters of the sytem
    n = model.NB;
    m_dim = n; % I assumed this
    B = eye(n, m_dim);

    % parameters for aghf
    tstack = linspace(0,T,N);          
    s = [0 logspace(-4, log10(smax), Ns-1)];
    G = eye(2*n+m_dim, 2*n+m_dim);
    G(1:2*n, 1:2*n) = G(1:2*n, 1:2*n) * lambda;

    tic
    sol = pdepe(m, ...
        @(t, s, y, DyDt) func_pde(t, s, y, DyDt, G, model, n, m_dim, B), ...
        @(t) func_ic(t, Y0, Yf, T), ...
        @(tl, xl, tr, xr, s) func_bc(tl, xl, tr, xr, s, Y0, Yf), ...
        tstack, s, de_opts);
    toc    

    % store solution
    save(fp_soln, "sol");

end

% initial condition
function yt_0 = func_ic(t, Y0, Yf, T)
    yt_0 = Y0 + t * (Yf - Y0)/T; % straight line connecting initial point to end point

    % The following lines are hard-coded for the double pendulum
    % yt_0(3) = Y0(3) + sin(pi*(t/T));
    % yt_0(4) = Y0(4) + sin(pi*(t/T));
    yt_0(3) = Y0(3) + sin(pi*(t/T));
    yt_0(4) = Y0(4) + sin(pi*(t/T));    
end

