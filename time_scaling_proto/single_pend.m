% We will test the time scaling implementation with pdepe.
% The test consists on solving the AGHF twice: 
% 1. with time horizon = 2 and time scaling = 1
% 2. with time horizon = 1 and time scaling = 2
% These two solutions should match.

close all;
clear all;
clc;

%% Add paths
% addpath("../aghf_c/urdf_aghf/n_link/sym_generated");
addpath("folder_sym/");

%% helper functions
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
s_max = 1;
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
