clear all;
% close all;
clc;
addpath("cheb_helper_functions/");
addpath("double_pendulum_dynamics/");
%% parameters of the single pendulum and flags for whether we want to see value of action functional at each step
g_v = 9.81; % gravity
l_v = 1.0; % length of the pendulum
m_v = 1.0; % mass of the pendulum
NB = 2; % number of bodies, 2 since we have two links in the double pendulum
Nact = 2; 
x0 = [-pi/2; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [pi/2; 0; 0; 0];
s_span = [0 10];
% x_max = [ pi; pi; 0.25; 0.25 ];
% x_max = [pi;pi;5;5];
x_max = [2; 0.5; 0.5; 0 ];
K = 1e5; %% this is the penalty term to ensure that x and xdot are related to one another
output = 0; %% if this is 1 then we output the value of the action functional and dx/ds at each step
cons = 1; %% if this is 1 then we have a constraint that we are evaluating 

%% parameters of spectral discretization
% N-1 is the number of chebyshev collocation nodes that are being solved for
% during the optimization
N = 7; 

%% compute the chebyshev nodes, differentiation matrix, truncated moments, and cheb poly evaluation on chebnodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative

% %% solve for the initial condition
% init_ps_stacked = ic_construct_control_constraint(D,x0,xf,N,NB);
% init_ps = reshape(init_ps_stacked,N+1,NB); % now the initial state for each component is a column vector 
% init_dps = D * init_ps; %% computing the derivative of the initial condition
% init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; %% now we've arranged it so that init_aps = [ q1 q2 q1_dot q2_dot ] without the initial conditions
% init_aps = init_aps(:);

%% straight line initial condition
init_ps(:,1) = linspace(xf(1),x0(1),N+1);
init_ps(:,2) = linspace(xf(2),x0(2),N+1);
init_ps(2:end-1,2) = pi/2;
init_dps(:,1) = linspace(xf(3),x0(3),N+1);
init_dps(:,2) = linspace(xf(4),x0(4),N+1);
% init_ps = reshape(init_ps_stacked,N+1,NB); % now the initial state for each component is a column vector 
% init_dps = D * init_ps; %% computing the derivative of the initial condition
init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; %% now we've arranged it so that init_aps = [ q1 q2 q1_dot q2_dot ] without the initial conditions
init_aps = init_aps(:);
x_max = repmat( x_max, 1, N + 1 );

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
    options = odeset('AbsTol', 1e-10, 'RelTol', 1e-10, 'OutputFcn', @(s,aps,flag) outputaghf(s, aps, flag, q, D, D2, K, x0, xf, N, NB, chebnodes, cons, x_max),'stats','on' );
else
    options = odeset('AbsTol', 1e-3, 'RelTol', 1e-3 );
end
%% do the actual integration
tic;
[ tau, sol ] = ode15s(@(s, aps) aghf(s, aps, D, D2, K, x0, xf, N, NB, cons, x_max), s_span, init_aps(:), options );
t_solve = toc

%% plot the trajectory and dtrajectory
aps = sol(end,:)';

% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];
figure; subplot(2,2,1); plot( t, q_mat * chebinterp(x(:,1))); hold on;
subplot(2,2,2); plot( t, q_mat * chebinterp(x(:,2)));
subplot(2,2,3); plot( t, q_mat * chebinterp(x(:,3)));
subplot(2,2,4); plot( t, q_mat * chebinterp(x(:,4)));

%% plot the end effector position 
q1 = q_mat * chebinterp(x(:,1));
q2 = q_mat * chebinterp(x(:,2));
figure; plot( cos(q1) + cos(q1+q2), sin(q1) + sin(q1+q2))
hold on;
rectangle('Position', [x_max(1,1)-x_max(3,1), x_max(2,1)-x_max(3,1), 2 * x_max(3,1), 2 * x_max(3,1)], ...
'Curvature', [1, 1], ...
'EdgeColor', 'b', ...
'LineWidth', 2);
hold on;
plot( cos(x(:,1)) + cos(x(:,1)+x(:,2)), sin(x(:,1)) + sin(x(:,1)+x(:,2)), 'r*')

