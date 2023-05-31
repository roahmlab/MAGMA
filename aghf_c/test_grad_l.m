%% testing on double pendulum
clear; clc;
% first symbolically
l1 = 1;
l2 = 1; 
m1 = 1; 
m2 = 1;
lambda = 1;
n = 2;
m = 2;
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

[M_s, C_s, B_s] = double_pendulum(l1, l2, m1, m2, x_s, g);
% F_d_sym = [x_s(3:4); inv(M_s)*(B_s*u_s - C_s); zeros(m, 1)];
F_d_sym = [x_s(n+1 : 2*n); inv(M_s)*(B_s*u_s - C_s); zeros(m, 1)];
L = (ydot - F_d_sym).' * G * (ydot - F_d_sym);
jac_L = jacobian(L, y_s);

% random values
% q1 = 0.1;
% q2 = 0.4;
% qd1 = 1;
% qd2 = 0.5;
% qdd1 = 0.1;
% qdd2 = 0.3;
% u1 = 2;
% u2 = 3;
% ud_1 = 5;
% ud_2 = 6;
q1 = rand(1, 1);
q2 = rand(1, 1);
qd1 = rand(1, 1);
qd2 = rand(1, 1);
qdd1 = rand(1, 1);
qdd2 = rand(1, 1);
u1 = rand(1, 1);
u2 = rand(1, 1);
ud_1 = rand(1, 1);
ud_2 = rand(1, 1);

s_values = [q_s; qd_s; qdd_s; u_s; ud_s];
r_values = [q1; q2; qd1; qd2; qdd1; qdd2; u1; u2; ud_1; ud_2];
jac_L_sym = double(subs(jac_L, s_values, r_values));

%% symbolic but by parts
% check why I had to some tranpsoses that I did not have in my notes
% p1_s = jacobian(F_d_sym.', y_s) * G * F_d_sym;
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
%%
% now the analytic path
M = double(subs(M_s, s_values, r_values));
C = double(subs(C_s, s_values, r_values));
B = double(subs(B_s, s_values, r_values));

q = double(subs(q_s, s_values, r_values));
qd = double(subs(qd_s, s_values, r_values));
qdd = double(subs(qdd_s, s_values, r_values));

u = double(subs(u_s, s_values, r_values));
ud = double(subs(ud_s, s_values, r_values));

n = 2;
m = 2;

dMdq = reshape(jacobian( M_s(:), q_s), [n, n, n]);
dMdq = double(subs(dMdq, s_values, r_values));

dCdx = jacobian(C_s, x_s);
dCdx = double(subs(dCdx, s_values, r_values));


% pL_py_an = get_pL_py(M, C, dMdq, dCdx, n, m, B, qd, qdd, u, ud, G);
[pL_py_an, p1_an, p2_an, p3_an, pMinv_py, pMinv_pq] = get_pL_py(M, C, dMdq, dCdx, n, m, B, qd, qdd, u, ud, G);
%%
jac_L_sym
pL_py_an.'
%% helper functions
function [H, C, B] = double_pendulum(l1, l2, m1, m2, x, g)
    q1 = x(1);
    q2 = x(2);
    qd_1 = x(3);
    qd_2 = x(4);

    H = [(m1+m2)*l1^2 + m2*l2^2 + 2*m2*l1*l2*cos(q2), m2*l2^2 + m2*l1*l2*cos(q2);
        m2*l2^2 + m2*l1*l2*cos(q2), m2 * l2^2
    ];
    C = [0, -m2*l1*l2*(2*qd_1 + qd_2)*sin(q2);
        m2*l1*l2*qd_1*sin(q2), 0];
    C = C * [qd_1; qd_2];
    tau_g = -g * [(m1+m2)*l1*sin(q1) + m2*l2*sin(q1+q2); m2*l2*sin(q1+q2)];
    C = C - tau_g;
    B = eye(2);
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