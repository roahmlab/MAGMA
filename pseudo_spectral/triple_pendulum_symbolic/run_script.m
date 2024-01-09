clear all;
close all;
clc;

addpath("cheb_helper_functions/");
addpath("triple_pendulum_symbolic/triple_pendulum_dynamics/");
addpath("aghf_fn/");

%% Parameters and flags of the pendulum
g_v = 9.81; % gravity
l_v = 1.0; % length of the pendulum
m_v = 1.0; % mass of the pendulum
NB = 3; % number of bodies, 3 for the triple pendulum
Nact = 3; % number of actuators
x0 = [-pi/2; 0; 0; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [ pi/2; 0; 0; 0; 0; 0];
% s_span = [0 1000];
s_span = [0 1];
K = 1e5; % penalty term to en sure that x and xdot are related to one another
output = 0; % if 1 then we output the value of the action functional and dx/ds at each step

%% Parameters for the pseudo-spectral discretization
% N-1 is the number of chebyshev collocation nodes that are being solved for
% during the optimization
N = 11;

%% compute the chebyshev nodes, differentiation matrix, truncated moments, 
%  and cheb poly evaluation on chebnodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative

%% Solve for the initial condition
init_ps_stacked = ic_construct_control_constraint(D,x0,xf,N,NB);
init_ps = reshape(init_ps_stacked,N+1,NB); % now the initial state for each component is a column vector 
init_dps = D * init_ps; % computing the derivative of the initial condition
% arrange it so that init_aps = [ q1 q2 q3 q1_dot q2_dot q3_dot] without the initial conditions
init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; 
init_aps = init_aps(:);

%% helper functions for plotting and evaluating actional functional in chebyshev basis
syms r % time
syms c [N, 1] %
dt = 1e-2;
t = (-1:dt:1)';
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT([0:N],r));
q_mat = apply_func_to_vector(q, t);

%% setup output and integration properties
if(output)
    options = odeset('AbsTol', 1e-10, 'RelTol', 1e-10, 'OutputFcn', @(s,aps,flag) outputaghf(s, aps, flag, q, D, D2, K, x0, xf, N, NB, chebnodes) );
else
    options = odeset('AbsTol', 1e-10, 'RelTol', 1e-10 );
end

%% do the actual integration
tic;
[ tau, sol ] = ode15s(@(s, aps) aghf(s, aps, D, D2, K, x0, xf, N, NB), s_span, init_aps(:), options );
t_solve = toc

%% plot the trajectory and dtrajectory
aps = sol(end,:)';

% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];

%% plotting
figure; 
subplot(3,2,1); plot( t, q_mat * chebinterp(x(:,1))); 
hold on;
subplot(3,2,2); plot( t, q_mat * chebinterp(x(:,2)));
subplot(3,2,3); plot( t, q_mat * chebinterp(x(:,3)));
subplot(3,2,4); plot( t, q_mat * chebinterp(x(:,4)));
subplot(3,2,5); plot( t, q_mat * chebinterp(x(:,5)));
subplot(3,2,6); plot( t, q_mat * chebinterp(x(:,6)));













