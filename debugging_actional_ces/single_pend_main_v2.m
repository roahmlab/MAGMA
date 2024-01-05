% single pendulum
clear all;
% close all;
clc;
restoredefaultpath;
addpath('func');
addpath('HF_models');
addpath('generated_files_double_pend');
addpath('generated_files');
addpath('plot_double_pend');

% addpath('symbolic_dynamics');
addpath('../aghf_c/urdf_aghf/n_link/sym_generated')

global M_manifold
global NGN
global dxds
global dxds_G_dxds

m = 1;
l = 1;
g = 9.8;

param_model = [m, l, g];
extra_params = containers.Map;
N=2; % # of states

%-------------------heat flow parameters--------------------------------%
% smax = 0.05; % without G_inverse
smax = 0.06;
tgrids = 1e2; % number of grids for t
sgrids = 1e5; % number of grids for s
intgrids = 100; % number of grids for integration using extracted control
k_sym_flag = 1; % flag for making k a variable
alpha_sym_flag = 1; % flag for making alpha a variable
% if the flags are set to 0, when changing k or alpha, one has to "clear
% all" and rerun the script.
flags = [k_sym_flag, alpha_sym_flag];
k = 50000;
alpha = 1;
params = [k alpha];
T = 1; % total time

X0 = [-pi/2; 0]; % initial value
Xf = [pi/2; 0]; % final value
Xinit = [X0 Xf]; % not sure how this matrix is being used
% set free/fixed bc, 1 for free, 0 for fixed
free_ind = [0 0;  %first column: initial value
            0 0]'; %second column: final value

%-------------------solve heat flow pde without drift------------------------------%
extra_params('AbsTol') = 1e-4;
extra_params('RelTol') = 1e-4;
[p, dp, xfull, xdrift, bufull, budrift, sol, Xs, Xf, Xint, U, s, t, tint, cost, cost_all, cost_u, T_solve,L,get_L,get_f, Xdot_int] = ...
    solve_HF(@single_pendulum_model,param_model,smax,tgrids,intgrids,sgrids,Xinit,T,params,flags,free_ind,extra_params);
%-------------------------------------------------------------------------%

%% Compute L
[L_cell, Lsum_arr] = generate_L_stack (sol,intgrids,get_L,T,params,tgrids,get_f,N);

%%
s_vec = linspace(0, smax, sgrids);
% s_vec = [0 logspace(-6,log10(smax),sgrids-1)];
dActional_ds = diff(Lsum_arr) / (s_vec(2) - s_vec(1));
figure()
plot(s_vec(1 : end-1), dActional_ds)
set(gca, 'YScale', 'log')

title("dActional / ds")
ylabel("dActional / ds")
%% Compute dx/ds*N*dx/ds

% figure;
% sgtitle("\int L and \int(dx/ds'*dx/ds)")
% subplot(1,2,1)
figure
plot(s_vec, Lsum_arr)
title('\int L')
ylabel('\int L')

%%
% subplot(1,2,2)
figure
plot(dxds_G_dxds)
title("\int(dx/ds)^2")
ylabel("\int(dx/ds)^2")

%%
% subplot(1,2,2)
figure
plot(NGN)
title("\int(N)^2")
ylabel("\int(N)^2")


%% PDEPE SOlution
%% get qddd numerically
qddd = diff(dp(2, :)) / (t(2) - t(1));
last_qddd = qddd(end);
qddd = [qddd, last_qddd];
%% just plot integrated path and full control
figure();
sgtitle(['PDEPE solution, t=',num2str(1/tgrids),'s']);
subplot(4, 1, 1);
plot(t, p(1, :));
title("q");

subplot(4, 1, 2);
plot(t, p(2, :));
title("qd");

subplot(4, 1, 3);
plot(t, dp(2, :));
title("qdd");

subplot(4, 1, 4);
plot(t, qddd);
title("qddd");

figure();

plot(tint, U(2,:))
title(['Control input, t=',num2str(1/tgrids),'s'])

% figure;
% u1 = U(1, :);
% u2 = U(2, :);
% 
% bu1 = bufull(1, :);
% bu2 = bufull(2, :);

% sgtitle("control")
% subplot(2,1,1)
% plot(t,u1,tint,bu1);
% legend('u1', 'bu1');
% 
% hold on
% subplot(2,1,2)
% plot(t,u2,tint,bu2);
% hold on
% simple_plot(Xs, Xint, Xf, U, bufull, t, tint)



%% Integrated solution
%% get qddd numerically
qddd = diff(Xdot_int(2, :)) / (t(2) - t(1));
last_qddd = qddd(end);
qddd = [qddd, last_qddd];
%% just plot integrated path and full control
figure();
sgtitle("Integrated solution");
subplot(4, 1, 1);
plot(t, Xint(1, :));
title("q");

subplot(4, 1, 2);
plot(t, Xint(2, :));
title("qd");

subplot(4, 1, 3);
plot(t, Xdot_int(2, :));
title("qdd");

subplot(4, 1, 4);
plot(t, qddd);
title("qddd");

figure();

plot(tint, budrift)
title("Control input")
% figure;
% u1 = U(1, :);
% u2 = U(2, :);
% 
% bu1 = bufull(1, :);
% bu2 = bufull(2, :);

% sgtitle("control")
% subplot(2,1,1)
% plot(t,u1,tint,bu1);
% legend('u1', 'bu1');
% 
% hold on
% subplot(2,1,2)
% plot(t,u2,tint,bu2);
% hold on
% simple_plot(Xs, Xint, Xf, U, bufull, t, tint)




















