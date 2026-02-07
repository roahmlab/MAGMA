% In this experiment we run the triple pendulum with progressive warm start
% spectral method for multiple number of basis functions while maintaining smax to a constant
% "low" value.

clear; clc; close all;

log_file = "exp_B_2.txt";
diary(log_file);
NB = 3;
x0 = [0; 0; 0; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [pi/2; 0; 0; 0; 0; 0]; % final angle at t = 1;
x0
xf
ini_N = 2;
step_N = 1;
max_N = 25;
g_v = 9.81;
m_v = 1;
l_v = 1;
s_max = 0.02;
fprintf("smax: %f \n", s_max);
dt = 1e-3;
ode_options = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);

[sol, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all, t, timing_matrix, ...
    q_matrix, x_fwd_matrix, N_vec] = ...
        run_stepper_basis(NB, x0, xf, ini_N, step_N, max_N, g_v, l_v, s_max, dt, ode_options);

% Plotting from q_matrix and x_fwd_matrix
%% x_fwd [q1; q2; q3; q1d; q2d; q3d], same for q_matrix
N_vec
timing_matrix
plot_from_matrices(NB, q_matrix, x_fwd_matrix, t, 1, N_vec, true);
diary off;
