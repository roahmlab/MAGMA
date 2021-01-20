clear all;
% close all;
clc;
restoredefaultpath
addpath("cheb_helper_functions/");
addpath("double_pendulum_pinocchio/");
addpath("double_pendulum_pinocchio/double_pendulum_dynamics/");
addpath("aghf_fn/");
addpath("extract_controls/");
addpath("sym_dynamics_pendulum/");
addpath('/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/');
addpath(genpath('/home/cesarramos/repos/AGHF/AGHF_pinnochio/'))
% Parameters
NB = 2;
x0 = [-pi/2; 0.1; 0; 0]; % initial angle and velocity at t = -1
xf = [ pi/2; -0.5; 0; 0];
s_max = 100;
K = 1e5;
N = 11;
abs_tol = 1e-10;
rel_tol = 1e-10;
urdf_fn = 'dpend_v6.urdf';
output = 1;
dt = 1e-2;

[tau, sol, t_solve] = run_2p_pino(NB, x0, xf, s_max, K, N, ...
    abs_tol, rel_tol, urdf_fn, output, dt);

fprintf("t_solve: %f", t_solve);
%% plot the trajectory and dtrajectory
t = (-1:dt:1)';
syms r % time
syms c [N, 1] %
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT([ 0 : N ], r));
q_mat = apply_func_to_vector(q, t);

aps = sol(end,:)';

% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];
figure; subplot(2,2,1); plot( t, q_mat * chebinterp(x(:,1))); hold on;
subplot(2,2,2); plot( t, q_mat * chebinterp(x(:,2)));
subplot(2,2,3); plot( t, q_mat * chebinterp(x(:,3)));
subplot(2,2,4); plot( t, q_mat * chebinterp(x(:,4)));
