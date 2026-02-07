%% This script generates all the data necessary to test the Cheb class in python
clear all;
clc;
close all;

addpath("cheb_helper_functions/");
addpath("double_pendulum_dynamics/");
%% Setup
p = 5; % degree of the polynomial
N = 2; % Number of bodies in the system
X0 = [-pi/2; 0; 0; 0];
Xf = [pi/2; 0; 0; 0];
syms r % time
syms c [p, 1] %
dt = 1e-2;
t = (-1:dt:1)';
Xi_col = rand(5, 1);
%% _compute_cheb_t: computes chebnodes(now called cheb_t)
%     TEST: Compute cheb_t in matlab using cheb_helper_function and store it. Then compare with the 
%           result in python.
cheb_t = (cos( pi * (0:p)/p))';
%% _compute_D: computes the differentiation matrix
%     TEST: idem as _compute_cheb_t
D = chebdiff(cheb_t, p); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative
%% _compute_q_func: computes q_func(a function). This function returns a vector of p+1 elements. Entry j-th
%     represents the j-th degree polynomial value. The argument of the function is time(scalar).
%     TEST: Call the equivalent function in matlab and compare the result with python.

% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q_func = matlabFunction(chebyshevT(0 : p, r));
%% _get_q_mat:
%     Each row represent time. Each column represent a different degree of the polynomial
%     TEST: idem as _compute_D
q_mat = apply_func_to_vector(q_func, t);
%% _get_cheb_coeffs: Given pseudo-spectral values computes the corresponding chebyshev coefficients.
%     TEST: idem as -compute_D, comparing with chebinterp(from matlab).
coeffs = chebinterp(Xi_col);
%% encode, decode: try encoding and decoding and making sure we obtain the same input.
% Done in python
%% get_joints_trajectory: Generates a trajectory from ps_values and t
%     TEST: make sure that the ps_values are part of the trajectory at times
% 
%% generate_ps_traj_line: Generates a initial trajectory that is a line connecting Xf and X0.
%     TEST: make sure that the ps_values are part of the trajectory at times
% 
%% generate_ps_traj_from_q_traj: 
%     TEST: make sure that the ps_values are part of the trajectory at times

% Store all the data in a .mat file that can be read by python.
FP_FOLDER = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/tests/matlab_files";
FN = "data_cheb.mat";
fp_data = FP_FOLDER + '/' + FN;
save(fp_data, 'p', 'N', 'X0', 'Xf', 'dt', 't', 'Xi_col', 'cheb_t', 'D', 'D2', 'q_mat', 'coeffs');






