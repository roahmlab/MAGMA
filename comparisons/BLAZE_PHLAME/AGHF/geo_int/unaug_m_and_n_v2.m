% Obtaining M and N symbolically for the unaugmented aghf
% dx(t, s) / dt = k * M (x, xdot) + N(x, xdot)
% The difference from the `unaug_m_m.m` file is that here we will consider G^{-1}(x) on the RHS
% and also will handle d/dt correctly.
clear all;
close all;
clc;


% Constants
Nact = 1;
NB = 1;

% Symbols will be x and xdot
u = sym('u', [Nact, 1], 'real');
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
syms k mass l real;
x = [q; qd];
xd = sym('xd', [2*NB, 1], 'real');

% Functions for dynamics
mass_fn = "D_1link_Ac_sg";
cor_fn = "C_1link_Ac_sg";
gravity_fn = "G_1link_Ac_sg";

mass_func = str2func(string(mass_fn));
cor_func = str2func(string(cor_fn)); % has to be multiplied by qdot
gravity_func = str2func(string(gravity_fn));

M = mass_func(mass, l, q);
C = cor_func(mass, l, q, qd);
g = gravity_func(mass, l, q);

% Matrices for the unaugmented version
F_bar_inv = blkdiag(eye(NB), M);
D = diag([k * ones(2*NB - Nact, 1); ones(Nact, 1)]);
G = F_bar_inv * D * F_bar_inv;
D_inv = simplify(inv(M));
F_d = [qd; -D_inv * (C * qd + g)];
L = (xd - F_d)' * G * (xd - F_d) * 0.5;

% Partials of the lagrangian
pL_px = sym('pL_px', [2*NB, 1], 'real');
pL_pxd = sym('pL_pxd', [2*NB, 1], 'real'); % this can also be computed by hand...
for ii = 1 : 2 * NB
    pL_px(ii) = diff(L, x(ii));
    pL_pxd(ii) = diff(L, xd(ii));
end
pL_px = simplify(pL_px);
pL_pxd = simplify(pL_pxd);

%%
syms qdd

%% Simple experiment: I want to verify that Euler-Lagrange is satified
% for an extremal curve
pL_px_func = matlabFunction(pL_px, "vars", {k, l, mass, q, qd, xd});
pL_pxd_func = matlabFunction(pL_pxd, "vars", {k, l, mass, q, qd, xd});
G_inv_func = matlabFunction(inv(G), "vars", {k, l, mass, q, qd, xd});

% generate a feasible trajectory
k_v = 10;
l_v = 1;
mass_v = 1;
q_v = 10*rand([NB, 1]);
qd_v = rand([NB, 1]);
u_v = rand([Nact, 1]);
M_v = mass_func(mass_v, l_v, q_v);
C_v = cor_func(mass_v, l_v, q_v, qd_v);
g_v = gravity_func(mass_v, l_v, q_v);
% 
% qdd_v = -inv(M_v) * (C_v * qd + g_v -u_v);
% qdd_v = double(qdd_v);
% xd_v = [qd_v; qdd_v];

N_points = 10000;
tspan = linspace(0, 1, N_points);
h_t = tspan(2) - tspan(1);
y0 = [-pi/2; 0.0];
ode_lambda = @(t, y) pendulum_dynamics(t, y, @(t) 2*t, mass_func, ...
    cor_func, gravity_func, mass_v, l_v);
[t, y] = ode45(ode_lambda, tspan, y0);
% get the trajectories
q_int = y(:, 1);
qd_int = y(:, 2);
[~, dy] = gradient(y, h_t);
qdd_int = dy(:, 2);

pL_px_values = zeros(2, N_points);
pL_pxd_values = zeros(2, N_points);
G_inv_values = zeros(2, 2, N_points);
for ii = 1 : N_points
    q_curr = q_int(ii);
    qd_curr = qd_int(ii);
    qdd_curr = qdd_int(ii);
    xd_curr = [qd_curr; qdd_curr];
    pL_px_values(:, ii) = pL_px_func(k_v, l_v, mass_v, q_curr, qd_curr, xd_curr);
    pL_pxd_values(:, ii) = pL_pxd_func(k_v, l_v, mass_v, q_curr, qd_curr, xd_curr);
    G_inv_values(:, :, ii) = G_inv_func(k_v, l_v, mass_v, q_curr, qd_curr, xd_curr);
end

% take the d/dt of pL_px_values
dt_pL_pxd_values = gradient(pL_pxd_values, h_t)';
% temp_d1 = gradient(pL_px_values(1, :), h_t);


% gradient(y, h_t);
% rhs_val = dt_pL_px_values - pL_pxd_values';
% norm(rhs_val)

%% Now we form M(.) and N(.)

% simplify(-G \ pL_px)
l_min = xd(NB + 1 : end) - F_d(NB + 1 : end);

% First we do part 1: note, d/dt will be indicated and not computed here
% Part 2 = d(b1)/dt + b2, b1 and b2 are vectors of dim 2n
b1 = xd - F_d; % with d/dt
b21 = inv(M)^2;
b22 = M^2; % with d/dt
b23 = l_min;

p2 = - inv(G) * pL_px;
syms k_pr; % this represents 1/k
p2_ext = subs(p2, 1/k, k_pr);
m_i = jacobian(p2_ext, k_pr);
m = jacobian(p2_ext, k);
n = p2 - m_i * (1/k) - m *k;

%% Testing that Part 1 goes to zero for a feasible trajectory
k_v = 1;
l_v = 1;
mass_v = 1;
q_v = 10*rand([NB, 1]);
qd_v = rand([NB, 1]);
u_v = rand([Nact, 1]);
M_v = mass_func(mass_v, l_v, q_v);
C_v = cor_func(mass_v, l_v, q_v, qd_v);
g_v = gravity_func(mass_v, l_v, q_v);
% 
qdd_v = -inv(M_v) * (C_v * qd + g_v -u_v);
qdd_v = double(qdd_v);
xd_v = [qd_v; qdd_v];

l_min_func = matlabFunction(l_min, "Vars", {l, q, qd, xd});
l_min_func(l_v, q_v, qd_v, xd_v);

% generate a feasible trajectory
tspan = linspace(0, 1, 10000);
h_t = tspan(2) - tspan(1);
y0 = [-pi/2; 0.0];
ode_lambda = @(t, y) pendulum_dynamics(t, y, @(t) 2*t, mass_func, ...
    cor_func, gravity_func, mass_v, l_v);
[t, y] = ode45(ode_lambda, tspan, y0);

q_int = y(:, 1);
qd_int = y(:, 2);
[~, dy] = gradient(y, h_t);
qdd_int = dy(:, 2);
l_path_values = zeros(size(q_int, 1), 1);
for ii = 1 : length(q_int)
    l_path_values(ii) = l_min_func(l_v, qd_int(ii), qdd_int(ii), ...
        [qd_int(ii); qdd_int(ii)]);
end
[dl_path] = gradient(l_path_values, h_t);

%%
k_v = 1;
l_v = 1;
mass_v = 1;
q_v = rand([NB, 1]);
qd_v = rand([NB, 1]);
u_v = rand([Nact, 1]);
M_v = mass_func(mass_v, l_v, q_v);
C_v = cor_func(mass_v, l_v, q_v, qd_v);
g_v = gravity_func(mass_v, l_v, q_v);
% 
qdd_v = -inv(M_v) * (C_v * qd + g_v -u_v);
% % qdd_v = -inv(M_v) * (C_v * qd + g_v);
qdd_v = double(qdd_v);
xd_v = [qd_v; qdd_v];
% 
% L_func = matlabFunction(L, "Vars", {k, l, mass, q, qd, xd});
% L_func(k_v, l_v, mass_v, q_v, qd_v, xd_v)
%%
p2_func = matlabFunction(p2, "Vars", {k, l, mass, q, qd, xd});
double(p2_func(k_v, l_v, mass_v, q_v, qd_v, xd_v))

%% Helper functions
function [dxdt] = pendulum_dynamics(t, x, u_func, mass_func, cor_func, g_func, m, l)
    q = x(1);
    qd = x(2);
    M = mass_func(m, l, q);
    C = cor_func(m, l, q, qd);
    g_func = g_func(m, l, q);
    qdd = M \ (u_func(t) - C * qd - g_func);
    dxdt = [qd; qdd];
end














































