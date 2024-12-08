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

NB = 2;

x_max = [1; 1; 1; 1];

scaling_ph1 = 1.0;


%% Generate the symbolic RHS
mass_fn = "D_" + string(NB) + "link_Ac_cm";
cor_fn = "C_" + string(NB) + "link_Ac_cm";
gravity_fn = "G_" + string(NB) + "link_Ac_cm";

upper_g_ph1 = @(x, xmax) x - xmax;
lower_g_ph1 = @(x, xmin) xmin - x;
act_fn_ph1 = @(g_val, c_cons) 0.5 + 0.5 .* tanh( c_cons * g_val );
barr_fn_ph1 = @(g_val, S_val, k_cons) k_cons .* (g_val.^2) * S_val;

% Generate the symbolic ph1 lagrangian terms
[dt_pb_pxd] = sym_lagr_constraint_dt_pL_cons_pxd(NB, folder_sym, mass_fn, cor_fn, gravity_fn, x_max, upper_g_ph1, lower_g_ph1, act_fn_ph1, barr_fn_ph1, "ph1");


%% comparing result with the old version matlab script
dt_pb_pxd = str2func(dt_pb_pxd);

load("data_dp_activated_state_constraints_dt_pb_pxd_phase1.mat")
dt_pb_pxd_res_1 = zeros(2*NB, num_tests);
for ii = 1 : num_tests
    dt_pb_pxd_eval = dt_pb_pxd(test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii), test_k(ii), scaling_ph1, test_k_cons(ii), c_cons);
    dt_pb_pxd_res_1(:, ii) = dt_pb_pxd_eval;
end
norm(dt_pb_pxd_res_1 - dt_pb_pxd_res)
