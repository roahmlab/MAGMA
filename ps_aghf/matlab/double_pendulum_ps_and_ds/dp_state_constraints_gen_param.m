clear all;
% close all;
clc;
addpath("cheb_helper_functions/");
addpath("double_pendulum_dynamics/");
addpath("../sym_generated/");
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
output = 0; %% if this is 1 then we output the value of the action functional and dx/ds at each step

%% parameters of spectral discretization
% N-1 is the number of chebyshev collocation nodes that are being solved for
% during the optimization
N = 11; 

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
abs_tol = 1e-10;
rel_tol = 1e-10;

if(output)
    options = odeset('AbsTol', abs_tol, 'RelTol', rel_tol, 'OutputFcn', @(s,aps,flag) outputaghf(s, aps, flag, q, D, D2, K, x0, xf, N, NB, chebnodes) );
else
    options = odeset('AbsTol', abs_tol, 'RelTol', rel_tol );
end

%%

cout = aghf(1, init_aps(:), D, D2, K, x0, xf, N,NB);
%% do the actual integration
tic;
% without velocity constraints
% [ tau, sol ] = ode15s(@(s, aps) aghf(s, aps, D, D2, K, x0, xf, N, NB), s_span, init_aps(:), options );

% with velocity constraints
k_cons = K;
x_max = [50; 50; 2; 1.0];
[ tau, sol ] = ode15s(@(s, aps) aghf_single_vel_cons(s, aps, D, D2, K, k_cons, x0, xf, N, NB, x_max), s_span, init_aps(:), options );

t_solve = toc

%% plot the trajectory and dtrajectory
aps = sol(end,:)';

% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];


figure; 
subplot(2,2,1); 
q1_t = q_mat * chebinterp(x(:,1)); 
plot( t, q1_t ); 
hold on; 
grid on;

subplot(2,2,2); 
q2_t = q_mat * chebinterp(x(:,2));
plot( t, q2_t);
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--');
end
grid on;

subplot(2,2,3);
q1d_t = q_mat * chebinterp(x(:,3));
plot( t, q1d_t ); 
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--');
end

grid on;

subplot(2,2,4);
q2d_t = q_mat * chebinterp(x(:,4));
plot( t, q2d_t );
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--');
end
grid on;

%% Store the parameters required to solve the same AGHF problem in python/cpp and compare the solutions
% tests/matlab_files/data_aghf_state_constraint_activated.mat
fp_data = "../../psaghf/tests/matlab_files/data_double_pendulum_aghf_soln_state_constraints.mat";

c_cons = 50.0;
% init_aps(:)
init_ps_values = init_aps(:);

save(fp_data, "g_v", "m_v", "NB", "Nact", "x0", "xf", "s_span", "K", "c_cons", "N", ...
    "chebnodes", "D", "D2", "k_cons", "x_max", "aps", "q1_t", "q2_t", "q1d_t", "q2d_t", ...
    "dt", "t", "abs_tol", "rel_tol", "init_ps_values");








































