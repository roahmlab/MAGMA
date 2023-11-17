%% double pendulum
clear all;
clc;
restoredefaultpath;
addpath('func');
addpath('HF_models');
addpath('generated_files_double_pend');
addpath('generated_files');
addpath('plot_double_pend');

% addpath('symbolic_dynamics');
addpath('../aghf_c/urdf_aghf/n_link/sym_generated')

m = 1;
l = 1;
g = 9.8;

param_model = [m, l, g];
extra_params = containers.Map;
N=2; % # of states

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

X0 = [pi/2; 1]; % initial value
Xf = [-pi/2; -1]; % final value
Xinit = [X0 Xf]; % not sure how this matrix is being used
% set free/fixed bc, 1 for free, 0 for fixed
free_ind = [0 0;  %first column: initial value
            0 0]'; %second column: final value
% free_ind = [0;  %first column: initial value
%             0]'; %second column: final value

%-------------------solve heat flow pde without drift------------------------------%
extra_params('AbsTol') = 1e-4;
extra_params('RelTol') = 1e-4;
[p, dp, xfull, xdrift, bufull, budrift, sol, Xs, Xf, Xint, U, s, t, tint, cost, cost_all, cost_u, T_solve,L,get_L,get_f] = ...
    solve_HF_N_num_der2(@single_pendulum_model_N_num_der,param_model,smax,tgrids,intgrids,sgrids,Xinit,T,params,flags,free_ind,extra_params);
%-------------------------------------------------------------------------%

[L_cell,L_stack] = generate_L_stack(sol,intgrids,get_L,T,params,tgrids,get_f,N,L); 

S_vals = linspace(0,smax,sgrids);
% plotting
plot_title = "Single pendulum G with Mass Matrix inverse";
single_pend_plot_func(t,tint,Xs,Xint,Xf,U,bufull,L_stack,plot_title,S_vals)


%% Testing with different G's

%-------------------solve heat flow pde without drift------------------------------%
extra_params('AbsTol') = 1e-4;
extra_params('RelTol') = 1e-4;
[p_2, dp_2, xfull_2, xdrift_2, bufull_2, budrift_2, sol_2, Xs_2, Xf_2, Xint_2, U_2, s_2, t_2, tint_2, cost_2, cost_all_2, cost_u_2, T_solve_2,L_2,get_L2,get_f2] = ...
    solve_HF(@single_pendulum_model_Gmod,param_model,smax,tgrids,intgrids,sgrids,Xinit,T,params,flags,free_ind,extra_params);
%-------------------------------------------------------------------------%

[L_cell2,L_stack2] = generate_L_stack(sol_2,intgrids,get_L2,T,params,tgrids,get_f2,N); 

% plotting
plot_title2 = "Single pendulum G with only Ks and 1s";
single_pend_plot_func(t_2,tint_2,Xs_2,Xint_2,Xf_2,U_2,bufull_2,L_stack2,plot_title2,S_vals)

%% Testing PDEPE with reduced N

%-------------------solve heat flow pde without drift------------------------------%
extra_params('AbsTol') = 1e-4;
extra_params('RelTol') = 1e-4;
[p, dp, xfull, xdrift, bufull, budrift, sol, Xs, Xf, Xint, U, s, t, tint, cost, cost_all, cost_u, T_solve,L,get_L,get_f] = ...
    solve_HF_onlyN(@single_pendulum_model,param_model,smax,tgrids,intgrids,sgrids,Xinit,T,params,flags,free_ind,extra_params);
%-------------------------------------------------------------------------%

[L_cell,L_stack] = generate_L_stack(sol,intgrids,get_L,T,params,tgrids,get_f,N); 

S_vals = linspace(0,smax,sgrids);
% plotting
plot_title = "Single pendulum G with Mass Matrix inverse";
single_pend_plot_func(t,tint,Xs,Xint,Xf,U,bufull,L_stack,plot_title,S_vals)



