%% This script generates all the data necessary to test the Cheb class in python
clear all;
clc;
close all;
%% Setup


%% _compute_cheb_t: computes chebnodes(now called cheb_t)
%     TEST: Compute cheb_t in matlab using cheb_helper_function and store it. Then compare with the 
%           result in python.
%% _compute_D: computes the differentiation matrix
%     TEST: idem as _compute_cheb_t
% 
%% _compute_q_func: computes q_func(a function). This function returns a vector of p+1 elements. Entry j-th
%     represents the j-th degree polynomial value. The argument of the function is time(scalar).
%     TEST: Call the equivalent function in matlab and compare the result with python.
% 
%% _get_q_mat:
%     Each row represent time. Each column represent a different degree of the polynomial
%     TEST: idem as _compute_D
% 
%% _get_cheb_coeffs: Given pseudo-spectral values computes the corresponding chebyshev coefficients.
%     TEST: idem as -compute_D, comparing with chebinterp(from matlab).
% 
%% encode, decode: try encoding and decoding and making sure we obtain the same input.
% 
%% get_joints_trajectory: Generates a trajectory from ps_values and t
%     TEST: make sure that the ps_values are part of the trajectory at times
% 
%% generate_ps_traj_line: Generates a initial trajectory that is a line connecting Xf and X0.
%     TEST: make sure that the ps_values are part of the trajectory at times
% 
%% generate_ps_traj_from_q_traj: 
%     TEST: make sure that the ps_values are part of the trajectory at times