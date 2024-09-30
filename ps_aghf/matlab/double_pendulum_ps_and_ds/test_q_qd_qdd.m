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
s_span = [0 100];
K = 1e5; %% this is the penalty term to ensure that x and xdot are related to one another
output = 1; %% if this is 1 then we output the value of the action functional and dx/ds at each step

%% parameters of spectral discretization
% N-1 is the number of chebyshev collocation nodes that are being solved for
% during the optimization
N = 5; 

%% compute the chebyshev nodes, differentiation matrix, truncated moments, and cheb poly evaluation on chebnodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative

%% solve for the initial condition
init_ps_stacked = ic_construct_control_constraint(D,x0,xf,N,NB);
init_ps = reshape(init_ps_stacked,N+1,NB); % now the initial state for each component is a column vector 
init_dps = D * init_ps; %% computing the derivative of the initial condition
init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; %% now we've arranged it so that init_aps = [ q1 q2 q1_dot q2_dot ] without the initial conditions
init_aps = init_aps(:);

init_x1 = linspace(xf(1), x0(1), numel(chebnodes) ).';
init_x2 = linspace(xf(2), x0(2), numel(chebnodes)).';
init_ps = [init_x1, init_x2];

init_dps = D * init_ps; % derivative of the initial condition
init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; 
init_aps = init_aps(:);

%%



