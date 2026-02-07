% Phase 1 Phase 2 using pseudospectral
% The RHS is the whole NMT!

close all;
clear all;
clc;

%% Add paths
addpath("folder_sym/");
addpath("cheb_helper_functions/");
addpath("double_pendulum_dynamics/");

%% folders and stuff
folder_sym = "folder_sym";

%% Parameters

% use_out_fcn = false;
NB = 2;
% obstacles = [-1.6, 0.574, 0, 0.4];
% obstacles = [-1.9, 0.6, 0, 0.4];
x_max = [1; 1; 1; 1];


% n_obstacles = size(obstacles, 1);

scaling_ph1 = 1.0;

% abs_tol = 1e-4;
% rel_tol = 1e-4;
% 
% x0 = [-pi/2; 0; 0; 0]; % initial angle and velocity at t = -1
% xf = [pi/2; 0; 0; 0];
% p = 11; % degree of the polynomial

%% Generate the symbolic RHS
mass_fn = "D_" + string(NB) + "link_Ac_cm";
cor_fn = "C_" + string(NB) + "link_Ac_cm";
gravity_fn = "G_" + string(NB) + "link_Ac_cm";

upper_g_ph1 = @(x, xmax) x - xmax;
lower_g_ph1 = @(x, xmin) xmin - x;
act_fn_ph1 = @(g_val, c_cons) 0.5 + 0.5 .* tanh( c_cons * g_val );
barr_fn_ph1 = @(g_val, S_val, k_cons) k_cons .* (g_val.^2) * S_val;

fk_fn = @(x) [ -cos(x(1, :));
                0; 
                sin(x(1, :))];

% Generate the symbolic ph1 lagrangian terms
[rhs_aghf_ph1, dL_dx_name_ph1, dL_dxd_name_ph1, L_ph1, b_ph1, g_max_ph1_fn, ...
    db_dx_fn] = ...
    sym_lagr_state_constraint(NB, ...
    folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn,...
         x_max, upper_g_ph1, lower_g_ph1, act_fn_ph1, barr_fn_ph1, "ph1");

%% comparing result with the old version matlab script
b = str2func(b_ph1);

% fn_B = fn_pre + "_" + "b_val_ph1_" + string(NB) + "link_arm_cm";
% fp_B = string(folder_sym) + "/" + fn_B;
% matlabFunction(barr_val, 'File', fp_B, 'Vars', ...
%     {x_s, xd_s, k, scaling, k_cons, c_cons});




load("data_dp_activated_state_constraints_barrier_phase1.mat")
barrier_value_1 = zeros(1, num_tests);
for ii = 1 : num_tests
    barrier_eval = b(test_X(:,ii), scaling_ph1, test_k_cons(ii), c_cons);
    barrier_value_1(:, ii) = barrier_eval;
end
norm(barrier_value_1 - barrier_res)
