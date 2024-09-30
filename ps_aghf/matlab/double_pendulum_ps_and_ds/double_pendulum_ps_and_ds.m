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
if(output)
    options = odeset('AbsTol', 1e-10, 'RelTol', 1e-10, 'OutputFcn', @(s,aps,flag) outputaghf(s, aps, flag, q, D, D2, K, x0, xf, N, NB, chebnodes) );
else
    options = odeset('AbsTol', 1e-10, 'RelTol', 1e-10 );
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
figure; subplot(2,2,1); 
plot( t, q_mat * chebinterp(x(:,1))); hold on; grid on;

subplot(2,2,2); 
plot( t, q_mat * chebinterp(x(:,2)));
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--');
end
grid on;

subplot(2,2,3); 
plot( t, q_mat * chebinterp(x(:,3))); 
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--');
end

grid on;

subplot(2,2,4); 
plot( t, q_mat * chebinterp(x(:,4))); 
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--');
end
grid on;

%%
% init_ps = [];
% for ii = 1 : NB
%     curr_init_x = linspace(xf(ii), x0(ii), numel(chebnodes)).';
%     init_ps = [init_ps, curr_init_x];
% end
% 
% init_dps = D * init_ps; % derivative of the initial condition
% init_aps = [ init_ps init_dps]; 
% D2 * init_aps;
% % init_aps = init_aps(:);
% 
% %% checking cout of the solution
% cout = aghf(1, aps, D, D2, K, x0, xf, N,NB);
% 
% %% looking at values of get_NM
% v = rand(2*NB*3, 1);
% % v = 4 : 1 : 2*NB*3;
% % v = linspace(4, 14, 2*NB*3) + round(rand(12, 1), 2);
% K = 10;
% % NM_expr = NM_2p(x1,x2,x3,x4,xd1,xd2,xd3,xd4,xdd1,xdd2,xdd3,xdd4,k_sym1);
% NM_val = NM_2p(v(1), v(2), v(3), v(4), v(5), v(6), v(7), v(8), v(9),  v(10), v(11), v(12), K);
% 
% 
% 








