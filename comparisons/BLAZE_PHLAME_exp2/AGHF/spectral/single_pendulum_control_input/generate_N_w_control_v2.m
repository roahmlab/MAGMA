clear; close all; clc;

NB = 1; % Number of bodies, for the double pendulum it is 2
Nact = 1; % Number of actuators, 2 for the fully actuated double pendulum
m_v = 1; % mass
g_v = 9.8; % gravity constant
l_v = 1; % length of the pendulums
k_sym = sym('k_sym', [1, 1], 'real'); % k of the riemmanian metric

% the max mag will be symbols
u_max_mag = sym('u_max', [Nact, 1], 'real');

% symbols
x = sym('x', [2*NB, 1], 'real');
xd = sym('xd', [2*NB, 1], 'real');
xdd = sym('xdd', [2*NB, 1], 'real');
xddd = sym('xddd', [2*NB, 1], 'real');
q = x(1 : NB);
qd = x(NB + 1 : 2 * NB);

% symbolic barrier for control
[~, u_real] = extract_point_control(x, xd, NB, @mass_func, @cor_func, ...
    @gravity_func, l_v, m_v);
barr = control_constraint_bf(u_max_mag, u_real); % the barrier function

% symbolic dynamics
M = mass_func(m_v, l_v, q);
C = cor_func(m_v, l_v, q, qd);
g = gravity_func(m_v, l_v, q);
F_bar_inv = blkdiag(eye(NB), M);
D = diag([k_sym * ones(2*NB - Nact, 1); ones(Nact, 1)]);
G = F_bar_inv * D * F_bar_inv;
% compute inverse of inertia matrix
if isa(M, 'sym')
    D_inv = simplify(inv(M), 'Steps', 100);
else
    D_inv = inv(M);
end

% Lagrangian
F_d = [qd; -D_inv * (C * qd + g)];
L = 0.5 .* barr * (xd - F_d)' * G * (xd - F_d);

% Partials of the lagrangian
pL_px = sym('pL_px', [2*NB, 1], 'real');
pL_pxd = sym('pL_pxd', [2*NB, 1], 'real'); % this can also be computed by hand...
for ii = 1 : 2 * NB
    pL_px(ii) = diff(L, x(ii));
    pL_pxd(ii) = diff(L, xd(ii));
end

% now we want to d/dt of pL_pxd
% for that we replace the symbols by functions of time
syms t 'real';
syms x1(t) x2(t);
syms xd1(t) xd2(t);
syms xdd1(t) xdd2(t);

assumeAlso([x1(t) x2(t)], 'real')
assumeAlso([xd1(t) xd2(t)], 'real')
assumeAlso([xdd1(t) xdd2(t)], 'real')

x_f = [x1(t); x2(t)];
xd_f = [xd1(t); xd2(t)];
xdd_f = [xdd1(t); xdd2(t)];

diff_vars = [ 
    diff(x1(t), t);
    diff(x2(t), t);
    diff(xd1(t), t);
    diff(xd2(t), t);
    x_f;
    xd_f;
    xdd_f;
];

new_vars = [
    xd(1);
    xd(2);
    xdd(1);
    xdd(2);
    x;
    xd;
    xdd;
];

% replace the vars with in pL_pxd since we will be taking a d/dt of it
pL_pxd_f = subs(pL_pxd, [x; xd], [x_f; xd_f]);
dt_pL_pxd_f = diff(pL_pxd_f, t); % derivative with respect to time
% replace back with the symbols that corresponds to the diff(.)
dt_pL_pxd = subs(dt_pL_pxd_f, diff_vars, new_vars );

% now we form the rhs of the AGHF
G_inv = simplify(inv(G), 'Steps', 100);

% rhs = simplify(G_inv * dt_pL_pxd - (G_inv * pL_px), 'Steps', 100);
% p1 = simplify(G_inv * dt_pL_pxd, 'Steps', 100);
% p2 = simplify(- (G_inv * pL_px), 'Steps', 100);
p1 = G_inv * dt_pL_pxd;
p2 = - (G_inv * pL_px);

%% Obtaining M and N

















































