clear all;
clc;
close all;

%
syms m1 m2 m3 l1 l2 g t 'real'
syms q1_v q2_v q1d_v q2d_v q1dd_v q2dd_v

% q = [q1(t), q2(t)];
% qp = [diff(q1(t), t), diff(q2(t), t)];
% 
% qv = [q1, q2];
% qvp = [q1p, q2p];

% Define kinetic energy for each mass
Tm1 = 0.5 * m1 * (l1/2 * q1d_v)^2;
Tm2 = 0.5 * m2 * (l1 * q1d_v + (l2/2) * q2d_v)^2;
Tm3 = 0.5 * m3 * (l1 * q1d_v + l2 * q2d_v)^2;
T = Tm1 + Tm2 + Tm3;

% Define potential energy for each mass
V1 = m1 * g * (l1/2) * sin(q1_v);
V2 = m2 * g * (l1 * sin(q1_v) + (l2/2) * sin(q1_v + q2_v));
V3 = m3 * g * (l1 * sin(q1_v) + l2 * sin(q1_v + q2_v));
V = V1 + V2 + V3;

% Define Lagrangian
L = simplify(T - V);

dL_dq1 = diff(L, q1_v);
dL_dq2 = diff(L, q2_v);
dL_dq1d = diff(L, q1d_v);
dL_dq2d = diff(L, q2d_v);

syms q1_f(t) q2_f(t)  % functions
q1d_f(t) = diff(q1_f,t);
q2d_f(t) = diff(q2_f,t);
q1dd_f(t) = diff(q1_f, t, t);
q2dd_f(t) = diff(q2_f, t, t);

% replace variables with functions
% dLdq_1_f = subs(dL_dq1, {q1_v, q2_v, q1d_v, q2d_v}, {q1_f q2_f q1d_f q2d_f});
% dLdq_2_f = subs(dL_dq2, {q1_v, q2_v, q1d_v, q2d_v}, {q1_f q2_f q1d_f q2d_f});

dL_dq1d_f = subs(dL_dq1d, {q1_v, q2_v, q1d_v, q2d_v}, {q1_f q2_f q1d_f q2d_f});
dL_dq2d_f = subs(dL_dq2d, {q1_v, q2_v, q1d_v, q2d_v}, {q1_f q2_f q1d_f q2d_f});

dt_dL_dq1d_f = diff(dL_dq1d_f, t);
dt_dL_dq2d_f = diff(dL_dq2d_f, t);


% dt_dL_dq1d = subs(dt_dL_dq1d_f, {q1_f q2_f q1d_f q2d_f, q1dd_f, q2dd_f}, ...
%     {q1_v, q2_v, q1d_v, q2d_v, q1dd_v, q2dd_v});

dt_dL_dq1d = subs(dt_dL_dq1d_f, {q1dd_f, q2dd_f}, ...
    {q1dd_v, q2dd_v});
dt_dL_dq1d = subs(dt_dL_dq1d, {q1d_f, q2d_f}, ...
    {q1d_v, q2d_v});
dt_dL_dq1d = subs(dt_dL_dq1d, {q1_f, q2_f}, ...
    {q1_v, q2_v});

dt_dL_dq2d = subs(dt_dL_dq2d_f, {q1dd_f, q2dd_f}, ...
    {q1dd_v, q2dd_v});
dt_dL_dq2d = subs(dt_dL_dq2d, {q1d_f, q2d_f}, ...
    {q1d_v, q2d_v});
dt_dL_dq2d = subs(dt_dL_dq2d, {q1_f, q2_f}, ...
    {q1_v, q2_v});


% % Euler-Lagrange equations
eq1 = simplify(dt_dL_dq1d - dL_dq1);
eq2 = simplify(dt_dL_dq2d - dL_dq2);
% 
% % Getting the evolution of q1dd, q2dd
sol = solve([eq1, eq2], [q1dd_v, q2dd_v]);

q1dd_eq = simplify(sol.q1dd_v);
q2dd_eq = simplify(sol.q2dd_v);

