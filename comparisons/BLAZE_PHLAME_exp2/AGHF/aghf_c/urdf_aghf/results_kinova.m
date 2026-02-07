
clear; close all; clc;

s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

% FP_FOLDER_CPS = '/home/cesarch/repos/CesarCode/urdf_aghf/ckp';
% kinova_fp = '/home/cesarch/repos/DRD/urdf/kinova.urdf';
% sol = load('/home/cesarch/repos/CesarCode/urdf_aghf/ckp/bic_lambda_500000000_smax_200kinova.mat');

%%
FP_BASE = pwd;
fp_low = strcat(FP_BASE, "/urdf_aghf/ckp/v2_lambda_500_smax_100kinova.mat");
fp_high = strcat(FP_BASE, "/urdf_aghf/ckp/v2_lambda_500000_smax_10000kinova.mat");

res_low = load(fp_low);
res_high = load(fp_high);

%% resuls and forward simulating

% get results
[Y_sol_l, Yd_sol_l, X_sol_l, Xd_sol_l, U_sol_l, Ud_sol_l] = s_plot.get_result_Y(res_low);
[Y_sol_h, Yd_sol_h, X_sol_h, Xd_sol_h, U_sol_h, Ud_sol_h] = s_plot.get_result_Y(res_high);

% forward simulate
[t_l, X_ode_l] = s_plot.get_fwd_dyn(@s_aghf.ode_func, res_low, Y_sol_l, Yd_sol_l);
[t_h, X_ode_h] = s_plot.get_fwd_dyn(@s_aghf.ode_func, res_high, Y_sol_h, Yd_sol_h);

% plotting


% comparing final deformation of the first two states with high lambda and low lambda
fig_num = 1;
idx_1 = 1;
idx_2 = 2;
s_plot.plot_ini_end_curve(res_low, res_high, idx_1, idx_2, fig_num);
%%
% plotting trajectory pde solution vs integrated solution
fig_num = 2;
idx_state = 1;
s_plot.plot_trajectory(Y_sol_l, X_ode_l, Y_sol_h, X_ode_h, idx_state, fig_num, res_low, res_high)

%%
% sol = sol.sol;
% n = 7; % should be moved somewhere else
% m_dim = n;
% Y0 = [pi/2; zeros(n-1, 1); zeros(n, 1); zeros(m_dim, 1)];
% Yf = [0.0; -pi/2; zeros(n-2, 1); zeros(n, 1); zeros(m_dim, 1)];
% T = 1.0;
% N = 200;
% Ns = 200;
% de_opts = odeset('AbsTol',1e-2);
% m = 0;
% tstack = linspace(0,T,N);
% model = create_model_from_urdf(kinova_fp);
% B = eye(n, m_dim);
%% Extracting out inputs and forward simulating dynamics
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
% 
% x0 = Y0(1 : 2*n);
% [t, X_ode] = ode15s(@(t, x) ode_func(t, x, U_sol, tstack, n, model, B), tstack, x0, de_opts);


%%
% G
% lambda = 50;
%  G = eye(2*n+m_dim, 2*n+m_dim);
%  G(1:2*n, 1:2*n) = G(1:2*n, 1:2*n) * lambda;
%  G
%%
% figure(1);
% plot(Y_sol(1, :)); hold on; plot(X_ode(:, 1));
% legend("pde sol", "fwd sol");

%%
% figure(2);
% hf_sol = sol;
% X = hf_sol(1, :, 1);
% Y = hf_sol(1, :, 2);
% plot(X,Y,'k','LineWidth',2);
% hold on;
% X_e = hf_sol(end, :, 1);
% Y_e = hf_sol(end, :, 2);
% plot(X_e,Y_e,'r','LineWidth',2);

%% visualizing deformation
% figure(3)                              
% hf_sol = sol;
% idx_1 = 15;
% idx_2 = 16;
% X = hf_sol(1, :, idx_1);
% Y = hf_sol(1, :, idx_2);
% plot(X,Y,'r','LineWidth',3); hold on;
% 
% h3 = plot(X,Y,'k','LineWidth',2);
% grid ON;
% title('2D configuration space curve');
% xlabel('q1');
% ylabel('q2');
% hold on;
% pause;
% 
% for i=1:Ns
%     X=hf_sol(i,:, idx_1);h3.XDataSource='X';
%     Y=hf_sol(i,:,idx_2);h3.YDataSource='Y';
%     refreshdata(h3,'caller');
%     drawnow;
%     pause(0.05);
% end

