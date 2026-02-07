% we want an analytic expression for N(.)

clear all;
close all;
clc;

% dynamical system parameters
NB = 2;
Nact = 2;
m_v = 1;
l_v = 1;

k_s = sym('k_s', [1, 1], 'real');
% symbols
x = sym('x', [2*NB, 1], 'real');
xd = sym('xd', [2*NB, 1], 'real');
xdd = sym('xdd', [2*NB, 1], 'real');
xddd = sym('xddd', [2*NB, 1], 'real');
q = x(1 : NB);
qd = x(NB + 1 : 2 * NB); 

D_func = @(q) mass_func_2p(m_v, l_v, q);
C_e_func = @(q, qd) cor_func_2p(m_v, l_v, q, qd);
G_func = @(q) gravity_func_2p(m_v, l_v, q);

D_s = D_func(q);
C_s = C_e_func(q, qd) * qd + G_func(q);
D_inv_s = inv(D_s);
%% 1.
% First we will compare the symbolic version we used to extract N(.)
% and a symbolic version to compute d/dt (dL / dxdot)

dL_dxd_s = [...
    k_s * (xd(1 : NB) - x(NB + 1 : 2 * NB)); ...
    (D_s*D_s) * ( xd(NB + 1 : 2 * NB) + D_inv_s * C_s );
];
dL_dxd_s = simplify(dL_dxd_s, 'Steps', 100);

% now we want to d/dt of pL_pxd
% for that we replace the symbols by functions of time
syms t 'real';
syms x1(t) x2(t) x3(t) x4(t);
syms xd1(t) xd2(t) xd3(t) xd4(t);
syms xdd1(t) xdd2(t) xdd3(t) xdd4(t);

assumeAlso([x1(t), x2(t), x3(t), x4(t)], 'real');
assumeAlso([xd1(t), xd2(t), xd3(t), xd4(t)], 'real');
assumeAlso([xdd1(t), xdd2(t), xdd3(t), xdd4(t)], 'real');

x_f = [x1(t); x2(t); x3(t); x4(t)];
xd_f = [xd1(t); xd2(t); xd3(t); xd4(t)];
xdd_f = [xdd1(t); xdd2(t); xdd3(t); xdd4(t)];
diff_vars = [ 
    diff(x1(t), t);
    diff(x2(t), t);
    diff(x3(t), t);
    diff(x4(t), t);
    diff(xd1(t), t);
    diff(xd2(t), t);
    diff(xd3(t), t);
    diff(xd4(t), t);
    x_f;
    xd_f;
    xdd_f;
];
new_vars = [
    xd(1);
    xd(2);
    xd(3);
    xd(4);
    xdd(1);
    xdd(2);
    xdd(3);
    xdd(4);
    x;
    xd;
    xdd;
];

dL_dxd_f = subs(dL_dxd_s, [x; xd], [x_f; xd_f]);
dt_dL_pxd_f = diff(dL_dxd_f); % derivative with respect to time
% replace back with the symbols that corresponds to the diff(.)
dt_pL_pxd_sym = subs(dt_dL_pxd_f, diff_vars, new_vars );
dt_pL_pxd_sym = simplify(dt_pL_pxd_sym);
dt_pL_pxd_func = matlabFunction(dt_pL_pxd_sym, "Vars", {k_s, x, xd, xdd, xddd});

%

dt_pL_pxd_func_corr = generate_p1_sym(@mass_func_2p, @cor_func_2p, @gravity_func_2p);

%
k_v = 2;
x_v = rand(NB*2, 1);
xd_v = rand(NB*2, 1);
xdd_v = rand(NB*2, 1);
xddd_v = rand(NB*2, 1);

res_1 = dt_pL_pxd_func(k_v, x_v, xd_v, xdd_v, xddd_v);
res_2 = dt_pL_pxd_func_corr(k_v, x_v, xd_v, xdd_v, xddd_v);
fprintf("testing d/dt of pL_pxd: %f \n", norm(res_1 - res_2));

%% 2. Second comparison between:
% -> d (dL/dxdot) / dt computed symbolically
% -> The same but using the chain rule from pg10 of our math 09_25_23

% for the symbolic version we require d (D') / dt, d (C) / dt

% D_s = D_func(q);
% C_s = C_e_func(q, qd) * qd + G_func(q);
% D_inv_s = inv(D_s);

% We create the inertia matrix that depends on time
D_f = subs(D_s, [x, xd], [x_f, xd_f]);
dt_D_f = diff(D_f);
% replace back with the symbols that correspond to diff
dt_D = subs(dt_D_f, diff_vars, new_vars);
% dt_pL_pxd_func = matlabFunction(dt_pL_pxd_sym, "Vars", {k_s, x, xd, xdd, xddd});
dt_D_func = matlabFunction(dt_D, "Vars", {x, xd, xdd, xddd});

% We create the coriolis vector that depends on time
C_f = subs(C_s, [x, xd], [x_f, xd_f]);
dt_C_f = diff(C_f);
% replace back
dt_C = subs(dt_C_f, diff_vars, new_vars);
dt_C_func = matlabFunction(dt_C, "Vars", {x, xd, xdd, xddd});

% here we are just computing the last two components of
%  dt_dL_dxd_chain
dt_dL_dxd_chain_sym = ...
    dt_D*D_s*xd(NB+1 : 2*NB) + D_s*dt_D*xd(NB+1 : 2*NB) + ...
    D_s*D_s*xdd(NB+1 : 2*NB) + dt_D*C_s + D_s*dt_C;
dt_dL_dxd_chain_sym = simplify(dt_dL_dxd_chain_sym, 'Steps', 20);
dt_dL_dxd_chain_func = matlabFunction(dt_dL_dxd_chain_sym, "Vars", ...
    {x, xd, xdd, xddd});

% compare numerically
k_v = 2;
x_v = rand(NB*2, 1);
xd_v = rand(NB*2, 1);
xdd_v = rand(NB*2, 1);
xddd_v = rand(NB*2, 1);

res_a1 = dt_pL_pxd_func_corr(k_v, x_v, xd_v, xdd_v, xddd_v);
res_a1 = res_a1(3:4); % 
res_a2 = dt_dL_dxd_chain_func(x_v, xd_v, xdd_v, xddd_v);

%% 3rd comparison
% d { D(q(t)) } / dt using diff vs
% D_dot = pD_pq1 * q1_dot + pD_pq2 * q2_dot
D_dot_tensor = diff(D_s, x(1)) * qd(1) + diff(D_s, x(2)) * xd(2);
D_dot_tensor - dt_D








