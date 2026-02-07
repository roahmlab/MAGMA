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

global M_manifold
global NGN
global dxds

m = 1;
l = 1;
g = 9.8;

param_model = [m, l, g];
extra_params = containers.Map;

%-------------------heat flow parameters--------------------------------%
smax = 10; % without G_inverse
tgrids = 10000; % number of grids for t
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
T = 2; % total time

% X0 = [pi/2; 0; 1; 0]; % initial value
% Xf = [-pi/2; 0; 0; 0]; % final value

%%Ram init cond
X0 = [-pi/2; 0; 0; 0]; % initial angle and velocity at t = -1
Xf = [-1.57159810672986; 0.142330779170039; -0.0518606913723064; 0.436326255898233]; 

Xinit = [X0 Xf]; % not sure how this matrix is being used
% set free/fixed bc, 1 for free, 0 for fixed
free_ind = [0 0 0 0;  %first column: initial value
            0 0 0 0]'; %second column: final value

%-------------------solve heat flow pde without drift------------------------------%
extra_params('AbsTol') = 1e-4;
extra_params('RelTol') = 1e-4;
[p, dp, xfull, xdrift, bufull, budrift, sol, Xs, Xf, Xint, U, s, t, tint, cost, cost_all, cost_u, T_solve,L,get_L,get_f] = ...
    solve_HF_doublepend(@double_pendulum_model,param_model,smax,tgrids,intgrids,sgrids,Xinit,T,params,flags,free_ind,extra_params);
%-------------------------------------------------------------------------%

%%
[L_cell,Lsum_arr] = generate_L_stack(sol,intgrids,get_L,T,params,tgrids,get_f); 

%% Compute dx/ds*N*dx/ds

% figure;
% sgtitle("\int L and \int(dx/ds'*dx/ds)")
% subplot(1,2,1)
figure
plot(Lsum_arr)
title('\int L')
ylabel('\int L')

% subplot(1,2,2)
figure
plot(NGN)
title("\int(dx/ds)^2")
ylabel("\int(dx/ds)^2")



%% PDEPE SOlution
%% get qddd numerically
qdd_ind = size(dp,1)/2;
qddd = diff(dp(qdd_ind+1:end, :)') / (tint(2) - tint(1));
last_qddd = qddd(end,:);
qddd = [qddd; last_qddd];
%% just plot integrated path and full control
figure();
sgtitle(['PDEPE solution, dt=',num2str(1/tgrids),'s']);
subplot(4, 1, 1);
plot(t, p(1, :),t, p(2, :));
title("q");
legend('q1','q2')

subplot(4, 1, 2);
plot(t, p(3, :),t, p(4, :));
title("qd");
legend('qd1','qd2')

subplot(4, 1, 3);
plot(t, dp(3, :),t, dp(4, :));
title("qdd");
legend('qdd1','qdd2')

subplot(4, 1, 4);
plot(t, qddd(:,1),t,qddd(:,2));
title("qddd");
legend('qdd1','qdd2')

figure();

plot(tint, U(3,:),tint, U(4,:))
title(['Control input, dt=',num2str(1/tgrids),'s'])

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



% %% Integrated solution
% %% get qddd numerically
% qddd = diff(Xdot_int(2, :)) / (t(2) - t(1));
% last_qddd = qddd(end);
% qddd = [qddd, last_qddd];
% %% just plot integrated path and full control
% figure();
% sgtitle("Integrated solution");
% subplot(4, 1, 1);
% plot(t, Xint(1, :));
% title("q");
% 
% subplot(4, 1, 2);
% plot(t, Xint(2, :));
% title("qd");
% 
% subplot(4, 1, 3);
% plot(t, Xdot_int(2, :));
% title("qdd");
% 
% subplot(4, 1, 4);
% plot(t, qddd);
% title("qddd");
% 
% figure();
% 
% plot(tint, budrift)
% title("Control input")
% % figure;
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




