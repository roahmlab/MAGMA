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

% %% Compute Chebyshev stuff
% chebnodes = (cos( pi * (0:p) / p))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
% D = chebdiff(chebnodes, p); %% this is used to compute the first derivative
% D2 = D^2; %% use this to compute the second derivative
% 
% % Generate initial guess which is a line
% init_x1 = linspace(xf(1), x0(1), numel(chebnodes) ).';
% init_x2 = linspace(xf(2), x0(2), numel(chebnodes)).';
% init_ps = [init_x1, init_x2];
% 
% init_dps = D * init_ps; % derivative of the initial guess
% init_aps = [ init_ps(2:end-1, :) init_dps(2:end-1, :) ]; 
% init_aps = init_aps(:);

%% comparing result with the old version matlab script
rhs_fun_ph1 = str2func(rhs_aghf_ph1);

load("../ps_aghf/tests/matlab_files/data_aghf_activated_state_constraints_phase1.mat")
AGHF_RHS_res_1 = zeros(2*NB, num_tests);
for ii = 1 : num_tests
    RHS_eval = rhs_fun_ph1(test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii), test_k(ii), scaling_ph1, test_k_cons(ii), c_cons);
    AGHF_RHS_res_1(:, ii) = RHS_eval;
end
norm(AGHF_RHS_res_1 - AGHF_RHS_res)


% %% generating test case for python C++
% num_tests = 1000;
% test_X = 2 .* rand(2*NB, num_tests);
% test_Xd = 2 .* rand(2*NB, num_tests);
% test_Xdd = 2 .* rand(2*NB, num_tests);
% test_k = rand(1, num_tests) .* 1e5;
% test_k_cons = rand(1, num_tests) .* 1e5;
% 
% c_cons = 50;
% 
% AGHF_RHS_res = zeros(2*NB, num_tests);
% for ii = 1 : num_tests
%     RHS_eval = rhs_fun_ph1(test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii), test_k(ii), scaling_ph1, test_k_cons(ii), c_cons);
%     AGHF_RHS_res(:, ii) = RHS_eval;
% end
% 
% 
% % 
% init_ps_values = init_aps(:);
% % p is the degree of the polynomial
% fp_data = '../ps_aghf/tests/matlab_files/data_dp_state_constraint_RHS.mat';
% save(fp_data, "num_tests", "test_X", "test_Xd", "test_Xdd", "test_k", "test_k_cons", "x_max", "c_cons", "AGHF_RHS_res");

