clear; clc; close all;

m = 1;
n = 2;
mc = 1;
mp = 1;
l = 1;
lambda = 1;
g = 9.81;
G = eye(2*n+m, 2*n+m);
G(1:2*n-m, 1:2*n-m) = G(1:2*n-m, 1:2*n-m) * lambda;

q_s = sym('q', [n, 1]);
qd_s = sym('qd', [n, 1]);
qdd_s = sym('qdd', [n, 1]);
x_s = [q_s; qd_s];
u_s = sym('u', [m, 1]);
ud_s = sym('ud', [m, 1]);
y_s = [x_s; u_s];
ydot = [qd_s; qdd_s; ud_s];

[M_s, C_s, B_s] = cart_pole(mc, mp, l, g, x_s);
F_d_sym = [x_s(n+1 : 2*n); inv(M_s)*(B_s*u_s - C_s); zeros(m, 1)];
L = (ydot - F_d_sym).' * G * (ydot - F_d_sym);
jac_L = jacobian(L, y_s);
%%
s_values = [q_s; qd_s; qdd_s; u_s; ud_s];
r_values = rand(3*n + 2*m, 1);
jac_L_sym = double(subs(jac_L, s_values, r_values));
%%
M = double(subs(M_s, s_values, r_values));
C = double(subs(C_s, s_values, r_values));
B = double(subs(B_s, s_values, r_values));

q = double(subs(q_s, s_values, r_values));
qd = double(subs(qd_s, s_values, r_values));
qdd = double(subs(qdd_s, s_values, r_values));

u = double(subs(u_s, s_values, r_values));
ud = double(subs(ud_s, s_values, r_values));

dMdq = reshape(jacobian( M_s(:), q_s), [n, n, n]);
dMdq = double(subs(dMdq, s_values, r_values));

dCdx = jacobian(C_s, x_s);
dCdx = double(subs(dCdx, s_values, r_values));

%%
p1_s = jacobian(F_d_sym, y_s).' * G * F_d_sym;
p2_s = (F_d_sym.') * G * jacobian(F_d_sym, y_s);
% p2_s = (F_d_sym.') * G * jacobian(F_d_sym, y_s).';
p2_s = p2_s.';
p3_s = -2 * jacobian(F_d_sym, y_s).' * G * ydot;

p1_val = double(subs(p1_s, s_values, r_values));
p2_val = double(subs(p2_s, s_values, r_values));
p3_val = double(subs(p3_s, s_values, r_values));

%% check the partial of the inverse of the mass matrix with respect to q
inv_M_s = inv(M_s);
pMinv_q_sym = zeros(n, n, length(q_s));
for i = 1 : length(q_s)
    par = jacobian(inv_M_s(:), q_s(i));
    pMinv_q_sym(:, :, i) = double(subs(reshape(par, [n, n]), s_values, r_values));
end
pMinv_q_sym

%%
[pL_py_an, p1, p2, p3, pMinv_py, pMinv_pq] = get_pL_py(M, C, dMdq, dCdx, n, m, B, qd, qdd, u, ud, G);
%%
jac_L_sym
pL_py_an'
%% helper functions
function [M, C, B] = cart_pole(mc, mp, l, g, x_s)
    x = x_s(1);
    theta = x_s(2);
    xdot = x_s(3);
    theta_dot = x_s(4);
    
    M = [mc + mp, mp * l * cos(theta);
         mp*l*cos(theta), mp * l^2];
    C = [0, -mp * l * theta_dot * sin(theta);
         0, 0];
    C = C * [xdot; theta_dot];
    Tg = [0; -mp * g * l * sin(theta)];
    C = C - Tg;
    B = [1; 0];
    
end

function [pL_py, p1, p2, p3, pMinv_py, pMinv_pq]= get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G)
    % M: intertia matrix
    % C: coriolis term
    % dM_dq: partial of inertia matrix with respect to q
    % dC_dx: partial of C with respect to x
    % n : dimension of q (number of joints)
    % m : dimension of u(number of control signals)
    % B: 
    % lambda: 
    % q: 
    % qd: 
    % qdd: 
    % u: 
    % ud: 
    % Note:
    % y = [q; qd; u], dim(y) = 2*n + m
    % x = [q; qd]

    pF_d_py = zeros(2*n + m, 2*n+m);
    pF_d_py(1 : n, n + 1 : 2 * n) = eye(n);

    % Block Z
    dC_dy = zeros(n, 2*n + m);
    dC_dy(:, 1 : 2*n) = dC_dx;
    Minv = inv(M);
    Minv_t = tensor(Minv);
    dMdq_t = tensor(dM_dq);
    C_t = tensor(C);   

    % Z_2
    % z2_2
    z2_2 = Minv * dC_dy;
    % z2_1
    % pMinv_pq = ttt(-Minv_t, ttm(dMdq_t, Minv, 1), 1);
    pMinv_pq = ttt(-Minv_t, ttm(dMdq_t, Minv, 2), 1);
    pMinv_py = zeros(n, n, 2*n+m);
    pMinv_py(:, :, 1 : n) = pMinv_pq;
    % z2_1_t = ttt(tensor(pMinv_py), C_t, 1);
    z2_1_t = ttv(tensor(pMinv_py), C, 1);
    z2_1 = zeros(n, 2*n+m);
    z2_1 = z2_1_t;
    % z2    
    z2 = z2_1 + z2_2;

    % Z_1
    % z1_1 = double(squeeze( ttt(tensor(pMinv_py), tensor(B*u), 1) ));
    z1_1 = double(ttv(tensor(pMinv_py), B*u, 1));
    pu_py = zeros(m, 2*n + m);
    pu_py(:, 2*n+1: 2*n +m) = eye(m);
    z1_2 = Minv * B * pu_py;

    % Z
    z1 = z1_1 + z1_2;
    Z = z1 - z2;
    pF_d_py(n+1 : 2 * n, :) = Z;

    % now the other components to obtain pL_py, L the lagrangian
    F_d = zeros(2*n + m, 1);
    F_d(1 : n) = qd;
    F_d(n+1 : 2 * n) = Minv * (B*u - C);
    
    % lambda = 50000;

    
    y_dot = [qd; qdd; ud];
    p1 = (pF_d_py.') * G * F_d;
    p2 = (F_d.') * G * pF_d_py;
    p2 = p2.';
    p3 = -2 * (pF_d_py.') * G * y_dot;
    
    % pL_py = p1 + p2.' + p3; % check why p2 is requiring a transpose    
    pL_py = p1 + p2 + p3; % check why p2 is requiring a transpose    
end