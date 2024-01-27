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
K = 1e10;
N = 11;
abs_tol = 1e-10;
rel_tol = 1e-10;
urdf_fn = 'dpend_v6.urdf';
output = 0;
dt = 1e-3;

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
% figure; subplot(2,2,1); plot( t, q_mat * chebinterp(x(:,1))); hold on;
% subplot(2,2,2); plot( t, q_mat * chebinterp(x(:,2)));
% subplot(2,2,3); plot( t, q_mat * chebinterp(x(:,3)));
% subplot(2,2,4); plot( t, q_mat * chebinterp(x(:,4)));

%% Get xdot for the nodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
% D2 = D^2; %% use this to compute the second derivative
% 
xd = D * x;

%% control extraction and forward simulation
X_t = zeros(2*NB, numel(t));
Xd_t = zeros(2*NB, numel(t));
U_real = zeros(NB, numel(t));
U_all = zeros(2*NB, numel(t));

for ii = 1 : 2 * NB
    X_t( ii, : ) = q_mat * chebinterp( x( :, ii ) );
    Xd_t( ii, : ) = q_mat * chebinterp( xd( :, ii ) );
end

%% extract control
fprintf("\nStarted extracting control\n");
for ii = 1 : numel(t)
    curr_x = X_t(:, ii);    
    curr_xd = Xd_t(:, ii);
    [u_all, u_real] = extract_point_control_pino(curr_x, curr_xd, which(urdf_fn));
    U_real(:, ii) = u_real;
    U_all(:, ii) = u_all;
end

fprintf("Finished extracting control\n");
%% forward simulation

lam_func = @(tau, x) ode_fwd_integrate(tau, x, U_real, t, urdf_fn);
options = odeset('RelTol', 1e-5, 'AbsTol', 1e-5);
fprintf("Started ode45 \n ");
[t_fwd, X_ode_fwd] = ode45(lam_func, t, x0, options);
fprintf("Finished ode45 \n ");

%% plot forward simulation vs ps solution
figure; 
hold on;
for ii = 1 : 2 * NB
    subplot(2,NB,ii); 
    plot( t, q_mat * chebinterp(x(:,ii))); hold on;
    plot(t, X_ode_fwd(:, ii))
end
hold off;

