close all;
clear all;
clc;
%%
clc;
%% Add paths
addpath("../../time_scaling_new_proto/folder_sym/");
addpath("../../time_scaling_new_proto/cheb_helper_functions/");
addpath("../../time_scaling_new_proto/double_pendulum_dynamics/");
addpath('../urdfs/pendulums/')
addpath('../../spectral/verify_N_pinnochio/')
addpath(genpath('../../AGHF_pinnochio/'))

urdf_filename = 'pen-2.urdf';

rng(134);
% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% choose Nt random configurations
Nt = 10;

% choose N random configurations
q = rand(model.NB, Nt);
qd = rand(model.NB, Nt);
qdd = rand(model.NB, Nt);
qddd = rand(model.NB, Nt);
k_num = rand(1) * 10;

%extract model info to pass to get_N
NB = model.NB;

%% Common variables
x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');
syms k_s real
syms a_s real

%% Random generate
num_tests = 1000;
test_X = rand(2*NB, num_tests);
test_Xd = rand(2*NB, num_tests);
test_Xdd = rand(2*NB, num_tests);
test_k = rand(1, num_tests) .* 1e5;
% a: Time scaling factor ranging from [0.1, 10]
test_a = rand(1, num_tests) .* 9.9 + 0.1;
test_a_inverse= 1./test_a;
AGHF_RHS_res = zeros(2*NB, num_tests);
AGHF_RHS_res_new = zeros(2*NB, num_tests);
difference = zeros(2*NB, num_tests);

%% Compare timescaling_aghf_rhs_2link_arm_cm(in1,in2,in3,k,scaling) and AGHF_rhs_func.m
for ii = 1 : num_tests
    RHS_eval = AGHF_rhs_func(test_k(ii), test_a_inverse(ii), test_X(:, ii), test_Xd(:, ii), test_Xdd(:, ii));
    AGHF_RHS_res(:, ii) = RHS_eval;
    RHS_eval_new = timescaling_aghf_rhs_2link_arm_cm(test_X(:, ii), test_Xd(:, ii), test_Xdd(:, ii),test_k(ii), test_a(ii));
    AGHF_RHS_res_new(:, ii) = RHS_eval_new;
    difference(:, ii) = RHS_eval - RHS_eval_new;
end


