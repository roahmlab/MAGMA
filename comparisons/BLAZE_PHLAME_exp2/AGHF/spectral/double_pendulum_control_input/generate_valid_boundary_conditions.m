% Given the dynamics of a double pendulum, initial state x0
% generate final states xf such that the control inputs are 
% between -10 and 10, and q, qdot are also between -10 and 10.
% ( We will brute force the solution )

clear; clc; close all;

% Parameters
x0 = [pi; 0; 0; 0]; % initial angle and velocity at t = -1
g_v = 9.81;
m_v = 1;
l_v = 1;
NB = 2;
t_ini = 0.0;
t_fin = 1.0; % final time for the simulation
% these two constraints are both for controls and q, qdot
MIN_VALUE = -10.0;
MAX_VALUE = 10.0;

dt_u = 1e-3;
time_u = t_ini : dt_u : t_fin;
% hard coded control
w = 1.0; % rad/s
A = 10; % amplitude
u1 = A .* sin(w .* time_u);
u2 = A .* sin(w .* time_u);
u = [u1; u2];


t_span = [t_ini, t_fin];

ode_func = @(tau, x) pendulum_dynamics(tau, x, u, time_u, m_v, l_v,...
    @mass_func, @cor_func, @gravity_func);
% it was ode15s, don't remember why
[t_sol, x_fwd] = ode45(ode_func, t_span, x0); 
% getting the max of the states
max_states = max(abs(x_fwd));
max_states
% getting the max of the controls
max_controls = max(abs(u.'));
max_controls
xf = x_fwd(end, :);
xf
