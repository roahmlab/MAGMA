clear all;
clc;
close all;

%%
syms m1 m2 m3 l1 l2 g t 'real'
syms q1 q2 'real'
syms q1d q2d 'real'
syms q1dd q2dd 'real'

syms q1(t) q2(t)

Tm1 = 0.5 * m1 * (l1/2 * q1d)^2;
Tm2 = 0.5 * m2 * (l1 * q1d + (l2/2) * q2d)^2;
Tm3 = 0.5 * m3 * (l1 * q1d + l2 * q2d)^2;
T = Tm1 + Tm2 + Tm3;

V1 = m1 * g * (l1/2) * sin(q1);
V2 = m2 * g * (l1 * sin(q1) + (l2/2) * sin(q1 + q2));
V3 = m2 * g * (l1 * sin(q1) + l2 * sin(q1 + q2));
V = V1 + V2 + V3;

L = simplify(T - V);

% Partial derivatives of L with respect to q1, q2, q1d, and q2d
dL_dq1 = diff(L, q1);
dL_dq2 = diff(L, q2);
dL_dq1d = diff(L, q1d);
dL_dq2d = diff(L, q2d);

% Time derivatives
diff_derivatives = {q1(t), q2(t), diff(q1, t), diff(q2, t), diff(q1, t, t), diff(q2, t, t)};
vec_derivatives = {q1, q2, q1d, q2d, q1dd, q2dd};

dL_dq1d_t = subs(dL_dq1d, vec_derivatives, diff_derivatives);
dL_dq2d_t = subs(dL_dq1d, vec_derivatives, diff_derivatives);

dt_dL_dq1d_t = diff(dL_dq1d_t, t);
dt_dL_dq2d_t = diff(dL_dq2d_t, t);


dt_dL_dq1d_t = subs(dt_dL_dq1d_t, diff_derivatives, vec_derivatives);
% dt_dL_dq2d_t = subs(dt_dL_dq2d_t, diff_derivatives, vec_derivatives);
% 
% 
% % Euler-Lagrange equations
% eq1 = simplify(dt_dL_dq1d_t - dL_dq1);
% eq2 = simplify(dt_dL_dq2d_t - dL_dq2);
% 
% % Getting the evolution of q1dd, q2dd
% sol = solve([eq1, eq2], [q1dd, q2dd]);
% 
% q1dd_eq = simplify(sol.q1dd);
% q2dd_eq = simplify(sol.q2dd);