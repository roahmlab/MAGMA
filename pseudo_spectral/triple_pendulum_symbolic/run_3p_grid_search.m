% Runs the NM-AGHF for specific values
function [tau, sol, t_solve] = run_3p_grid_search(NB, x0, xf, s_max, K, N, abs_tol, rel_tol)

s_span = [0 s_max];

%% compute the chebyshev nodes, differentiation matrix, truncated moments, 
%  and cheb poly evaluation on chebnodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative


%% Solve for the initial condition
% init_ps_stacked = ic_construct_control_constraint(D,x0,xf,N,NB);
% init_ps = reshape(init_ps_stacked,N+1,NB); % now the initial state for each component is a column vector 
% init_dps = D * init_ps; % computing the derivative of the initial condition
% % arrange it so that init_aps = [ q1 q2 q3 q1_dot q2_dot q3_dot] without the initial conditions
% init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; 
% init_aps = init_aps(:);

%% Solve for the initial condition with a straight line
init_x1 = linspace(xf(1), x0(1), N + 1).';
init_x2 = linspace(xf(2), x0(2), N + 1).';
init_x3 = linspace(xf(3), x0(3), N + 1).';
init_ps = [init_x1, init_x2, init_x3];
init_dps = D * init_ps; % computing the derivative of the initial condition
% arrange it so that init_aps = [ q1 q2 q3 q1_dot q2_dot q3_dot] without the initial conditions
init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; 
init_aps = init_aps(:);

%% ode15s options
options = odeset('AbsTol', abs_tol, 'RelTol', rel_tol);

% do the actual integration
tic;
[ tau,  sol ] = ode15s( @(s, aps) aghf(s, aps, D, D2, K, x0, xf, N, NB), ...
    s_span,  init_aps(:), options);
t_solve = toc;



end

