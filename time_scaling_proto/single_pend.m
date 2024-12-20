% We will test the time scaling implementation with pdepe.
% The test consists on solving the AGHF twice: 
% 1. with time horizon = 2 and time scaling = 1
% 2. with time horizon = 1 and time scaling = 2
% These two solutions should match.
addpath("../ps_aghf/matlab/double_pendulum_ps_and_ds/cheb_helper_functions/");
% close all;
clear all;
clc;

%% Add paths
addpath("folder_sym/");

folder_sym = "folder_sym"; % where we will store the symbolic RHS

%% Generate the symbolic RHS
NB = 1;
mass_fn = "D_" + string(NB) + "link_Ac_cm";
cor_fn = "C_" + string(NB) + "link_Ac_cm";
gravity_fn = "G_" + string(NB) + "link_Ac_cm";
sym_lagr_gen_cm_NON_augmented(NB, folder_sym, mass_fn, cor_fn, gravity_fn);


%% Parameters

% Common to both
k = 10000;
s_max = 1e2;
t_grids = 1e2;
s_grids = 1e3;
abs_tol = 1e-13;
rel_tol = 1e-13;
x0 = zeros(2*NB, 1);
x0(1) = -pi/2;
xf = zeros(2*NB, 1);
xf(1) = pi/2;

% For run 1
T_1 = 5;
scaling_1 = 1.0;

% For run 2
T_2 = 1;
scaling_2 = T_1/T_2;

%% Solve the aghf

% 1)
[res_1, t_solve_1, t_stack_1] = run_main_sym(k, x0, xf, T_1, s_max, t_grids, s_grids, abs_tol, ...
    rel_tol, NB, scaling_1);
% 2)
[res_2, t_solve_2, t_stack_2] = run_main_sym(k, x0, xf, T_2, s_max, t_grids, s_grids, abs_tol, ...
    rel_tol, NB, scaling_2);

%% Extracting solutions
sol_1 = squeeze( res_1(end, :, :) );
sol_2 = squeeze( res_2(end, :, :) );

l1 = sprintf('T=%d, scaling=%d', T_1, scaling_1);
l2 = sprintf('T=%d, scaling=%d', T_2, scaling_2);

figure;
sgtitle("q")
subplot(3, 1, 1);
plot(t_stack_1, sol_1(:, 1), "Color", "blue");
legend(l1);
subplot(3, 1, 2);
plot(t_stack_2, sol_2(:, 1), "Color", "red");
legend( l2 );
subplot(3, 1, 3);
plot(t_stack_1, sol_1(:, 1), 'Color', 'blue'); 
hold on;
plot(t_stack_1, sol_2(:, 1), 'Color', 'red'); 
legend(l1, l2);


figure;
sgtitle("qd")
subplot(3, 1, 1);
plot(t_stack_1, sol_1(:, 2), "Color", "blue");
legend(l1);
subplot(3, 1, 2);
plot(t_stack_2, sol_2(:, 2), "Color", "red");
legend(l2);
subplot(3, 1, 3);
plot(t_stack_1, sol_1(:, 2), 'Color', 'blue'); 
hold on;
plot(t_stack_1, sol_2(:, 2), 'Color', 'red'); 
legend(l1, l2);

%% Store the parameters required to solve the same AGHF problem in python/cpp and compare the solutions
% tests/matlab_files/data_aghf_single_pendulum_timescaling.mat
fp_data = "../ps_aghf/tests/matlab_files/data_aghf_single_pendulum_timescaling.mat";

% parameters copied from dp_state_constraints_gen_param.m
% N-1 is the number of chebyshev collocation nodes that are being solved for
% during the optimization
N = 7; 
s_span = [0, s_max];
K = k; %% this is the penalty term to ensure that x and xdot are related to one another
c_cons = 1000.0;
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative
k_cons = k;
x_max = [50; 1.0];
aps = x0;
% init_aps(:)
% init_ps_values = init_aps(:);
q1_t = sol_1(:, 1);
q2_t = sol_2(:, 1);
q1d_t = sol_1(:, 2);
q2d_t = sol_2(:, 2);
dt = t_stack_1(2) - t_stack_1(1);
t = t_stack_1;
init_ps_values = sol_1(1, :)';

save(fp_data, "NB", "N", "x0", "xf", "s_span", "K", "c_cons", "chebnodes", ...
"D", "D2", "k_cons", "x_max", "aps", "q1_t", "q2_t", "q1d_t", "q2d_t", ...
"dt", "t", "abs_tol", "rel_tol", "init_ps_values");   
