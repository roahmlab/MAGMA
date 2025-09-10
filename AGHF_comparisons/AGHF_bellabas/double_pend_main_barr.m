%% double pendulum
clear all;
% clc;
restoredefaultpath;
addpath('func');
addpath('HF_models');
addpath('generated_files_double_pend');
addpath('generated_files');
addpath('plot_double_pend');
addpath('barrier_funcs');

% addpath('symbolic_dynamics');
addpath('../../aghf_c/urdf_aghf/n_link/sym_generated')

global M_manifold
global NGN
global dxds
global dxds_G_dxds

m = 1;
l = 1;
g = 9.8;

param_model = [m, l, g];
extra_params = containers.Map;
N=4; % # of states

%-------------------heat flow parameters--------------------------------%
smax = 0.05; % without G_inverse
tgrids = 100; % number of grids for t
sgrids = 50; % number of grids for s
intgrids = 10000; % number of grids for integration using extracted control
k_sym_flag = 1; % flag for making k a variable
alpha_sym_flag = 1; % flag for making alpha a variable
% if the flags are set to 0, when changing k or alpha, one has to "clear
% all" and rerun the script.
flags = [k_sym_flag, alpha_sym_flag];
k = 50000;
alpha = 1;
params = [k alpha];
T = 1; % total time

X0 = [-pi/2; 0; 0;0]; % initial value
Xf = [pi/2;   0; 0;0 ]; % final value
Xinit = [X0 Xf]; % not sure how this matrix is being used
% set free/fixed bc, 1 for free, 0 for fixed
free_ind = [0 0 0 0;  %first column: initial value
            0 0 0 0]'; %second column: final value

Xmax = [100;100;4.5;4.5];
Umax = 100*ones(4,1);

%-------------------solve heat flow pde without drift------------------------------%
extra_params('AbsTol') = 1e-4;
extra_params('RelTol') = 1e-4;
% extra_params('control_barr') = 'control_constraint_bf';
extra_params('control_barr') = [];
extra_params('state_barr') = 'state_constraint_bf';
extra_params('Xmax') = Xmax;
extra_params('Umax') = Umax;

tic
[p, dp, xfull, xdrift, bufull, budrift, sol, Xs, Xf, Xint, U, s, t, tint, cost, cost_all, cost_u, T_solve,L,get_L,get_f, Xdot_int,get_F] = ...
    solve_HF_barr(@double_pendulum_model_barr,param_model,smax,tgrids,intgrids,sgrids,Xinit,T,params,flags,free_ind,extra_params);
toc
%-------------------------------------------------------------------------%

%%
S_vals = linspace(0,smax,sgrids);
% plotting
plot_title = "G with Mass Matrix inverse";
double_pend_plot_func(t,tint,Xs,Xint,Xf,U,bufull,[],plot_title,S_vals)


%% Compute L
% [L_cell, Lsum_arr] = generate_L_stack (sol,intgrids,get_L,T,params,tgrids,get_f,N);
[L_cell, Lsum_arr, U_cell, U_int] = generate_LandU_stack(sol,intgrids,get_L,T,params,tgrids,get_f,N,get_F,extra_params);

%% Compute dx/ds*N*dx/ds

% figure;
% sgtitle("\int L and \int(dx/ds'*dx/ds)")
% subplot(1,2,1)
figure
plot(Lsum_arr)
title('\int L')
ylabel('\int L')

figure
plot(U_int)
title('\int u^2')
ylabel('\int u^2')


% subplot(1,2,2)
figure
plot(dxds_G_dxds)
title("\int(dx/ds)^2")
ylabel("\int(dx/ds)^2")


% subplot(1,2,2)
figure
plot(NGN)
title("\int(N)^2")
ylabel("\int(N)^2")


M_err = p(3:4,:)-dp(1:2,:);
figure
sgtitle("M error")
subplot(2,1,1)
plot(M_err(1,:))
title("xd1 error")
ylabel("xd1 error")
subplot(2,1,2)
plot(M_err(2,:))
title("xd2 error")
ylabel("xd2 error")

%%
S_vals = linspace(0,smax,sgrids);
% plotting
plot_title = "t = 0.01s Double Pendulum";
double_pend_plot_func(t,tint,Xs,Xint,Xf,U,bufull,Lsum_arr,plot_title,S_vals)


