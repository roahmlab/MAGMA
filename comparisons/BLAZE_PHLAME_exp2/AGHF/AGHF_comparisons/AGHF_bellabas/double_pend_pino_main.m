%% double pendulum
clear all;
clc;
restoredefaultpath;
addpath('func');
addpath('HF_models');
addpath('generated_files');
addpath('generated_files');
addpath('plot_double_pend');

% addpath('symbolic_dynamics');
addpath('../../aghf_c/urdf_aghf/n_link/sym_generated')
addpath('/home/cesarramos/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio')

global M_manifold
global NGN
global dxds
global dxds_G_dxds

m = 1;
l = 1;
g = 9.8;

param_model = [m, l, g];
extra_params = containers.Map;
N = 4; % # of states

%-------------------heat flow parameters--------------------------------%
smax = 10; % without G_inverse
tgrids = 1e2; % number of grids for t, how much we are discretizing time
sgrids = 1e3; % number of grids for s, just tells ode15s how many intermediate trajectory solutions to return

intgrids = 10000; % number of grids for integration using extracted control
k_sym_flag = 1; % flag for making k a variable
alpha_sym_flag = 1; % flag for making alpha a variable
% if the flags are set to 0, when changing k or alpha, one has to "clear
% all" and rerun the script.
flags = [k_sym_flag, alpha_sym_flag];
k = 1e5;
alpha = 1;
params = [k alpha];
T = 2; % total time

X0 = [-pi/2; 0; 0;0]; % initial value
Xf = [pi/2;   0; 0;0 ]; % final value
Xinit = [X0 Xf]; % not sure how this matrix is being used
% set free/fixed bc, 1 for free, 0 for fixed
free_ind = [0 0 0 0;  %first column: initial value
            0 0 0 0]'; %second column: final value

%-------------------solve heat flow pde without drift------------------------------%
extra_params('AbsTol') = 1e-10;
extra_params('RelTol') = 1e-10;
tic
[p, dp, xfull, xdrift, bufull, budrift, sol, Xs, Xf, Xint, U, s, ...
    t, tint, cost, cost_all, cost_u, T_solve,L, get_L, get_f, Xdot_int,get_F] = ...
    solve_HF_pino(@double_pendulum_model, param_model, smax, tgrids, intgrids, sgrids,...
    Xinit, T, params, flags, free_ind, extra_params);
toc
%-------------------------------------------------------------------------%

%% Compute L
[L_cell, Lsum_arr] = generate_L_stack (sol,intgrids,get_L,T,params,tgrids,get_f,N);
% [L_cell, Lsum_arr, U_cell, U_int] = generate_LandU_stack(sol, intgrids, get_L, T, params, ...
%     tgrids, get_f, N, get_F);

%% Compute dx/ds*N*dx/ds

figure;
sgtitle("\int L and \int(dx/ds'*dx/ds)")
subplot(1,2,1)
figure
plot(Lsum_arr)
title('\int L')
ylabel('\int L')
% 
% figure
% plot(U_int)
% title('\int u^2')
% ylabel('\int u^2')
% 
% 
% % subplot(1,2,2)
% figure
% plot(dxds_G_dxds)
% title("\int(dx/ds)^2")
% ylabel("\int(dx/ds)^2")
% 
% 
% % subplot(1,2,2)
% figure
% plot(NGN)
% title("\int(N)^2")
% ylabel("\int(N)^2")

%%
S_vals = linspace(0,smax,sgrids);
% plotting
plot_title = "G with Mass Matrix inverse";
% double_pend_plot_func(t, tint, Xs, Xint, Xf, U, bufull, Lsum_arr, plot_title, S_vals)
double_pend_plot_func(t, tint, Xs, Xint, Xf, U, bufull, [], plot_title, S_vals)


