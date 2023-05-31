% first I will obtain M, M^{-1}, C, pC_pq, pM_pq, ( pMinv_pq )
% then compute "analytically" (not symbolically) partial L / partial x

close all; clear; clc;

urdf_filename = '/home/cesarch/repos/DRD/urdf/iiwa14.urdf';

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

%%
n = model.NB;
m = n; % fully actuated, I assumed this

q = rand(n, 1);
qd = rand(n, 1);
qdd = rand(n, 1);
u = rand(m, 1);
ud = rand(m, 1);
% Arbitrarily chosen B
B = eye(n, m);
[M, C, dMdq, dCdx] = differentiate_FDcrb(model, q, qd);
lambda = 50000;


%% getting the partial derivatives required for AGHF
G = eye(2*n+m, 2*n+m);
G(1:2*n-m, 1:2*n-m) = G(1:2*n-m, 1:2*n-m) * lambda;
pL_py_f = get_pL_py(M, C, dMdq, dCdx, n, m, B, lambda, q, qd, qdd, u, ud, G);

%% testing on double pendulum
% first symbolically
l1 = 1; l2 = 1; m1 = 1; m2 = 1;
lambda = 100;
n = 2;
m = 2;
g = 9.81;
G = eye(2*n+m, 2*n+m);
G(1:2*n-m, 1:2*n-m) = G(1:2*n-m, 1:2*n-m) * lambda;

q_s = sym('q', [2, 1]);
qd_s = sym('qd', [2, 1]);
qdd_s = sym('qdd', [2, 1]);
x_s = [q_s; qd_s];
u_s = sym('u', [2, 1]);
ud_s = sym('ud', [2, 1]);
y_s = [x_s; u_s];
ydot = [qd_s; qdd_s; ud_s];

[M_s, C_s, B_s] = double_pendulum(l1, l2, m1, m2, x_s, g);
F_d_sym = [x_s(3:4); inv(M_s)*(B_s*u_s - C_s); zeros(2, 1)];
L = (ydot - F_d_sym).' * G * (ydot - F_d_sym);
jac_L = jacobian(L, y_s);

% random values
q1 = 0.1;
q2 = 0.4;
qd1 = 1;
qd2 = 0.5;
qdd1 = 0.1;
qdd2 = 0.3;
u1 = 2;
u2 = 3;
ud_1 = 5;
ud_2 = 6;
s_values = [q_s; qd_s; qdd_s; u_s; ud_s];
r_values = [q1; q2; qd1; qd2; qdd1; qdd2; u1; u2; ud_1; ud_2];
jac_L_sym = double(subs(jac_L, s_values, r_values));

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
dMdq = reshape(jacobian(M_s(:), q_s), [2, 2, 2]);
dMdq = double(subs(dMdq, s_values, r_values));

dCdx = jacobian(C_s, x_s);
dCdx = double(subs(dCdx, s_values, r_values));


pL_py_an = get_pL_py(M, C, dMdq, dCdx, n, m, B, lambda, q, qd, qdd, u, ud, G);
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

function pL_py = get_pL_py(M, C, dM_dq, dC_dx, n, m, B, lambda, q, qd, qdd, u, ud, G)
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
    pMinv_pq = ttt(-Minv_t, ttt(dMdq_t, Minv_t, 1), 1);
    pMinv_py = zeros(n, n, 2*n+m);
    pMinv_py(:, :, 1 : n) = pMinv_pq;
    z2_1_t = ttt(tensor(pMinv_py), C_t, 1);
    z2_1 = zeros(n, 2*n+m);
    z2_1 = z2_1_t(:, :, 1);
    % z2    
    z2 = z2_1 + z2_2;

    % Z_1
    z1_1 = double(squeeze( ttt(tensor(pMinv_py), tensor(B*u), 1) ));
    pu_py = zeros(m, 2*n + m);
    pu_py(:, 2*n+1: 2*n +m) = eye(m);
    z1_2 = Minv * B * pu_py;

    % Z
    z1 = z1_1 + z1_2;
    Z = z1 + z2;
    pF_d_py(n+1 : 2 * n, :) = Z;

    % now the other components to obtain pL_py, L the lagrangian
    F_d = zeros(2*n + m, 1);
    F_d(1 : n) = qd;
    F_d(n+1 : 2 * n) = Minv * (B*u - C);
    
    % lambda = 50000;

    
    y_dot = [qd; qdd; ud];
    p1 = (pF_d_py.') * G * F_d;
    p2 = (F_d.') * G * pF_d_py;
    p3 = -2 * (pF_d_py.') * G * y_dot;
    
    pL_py = p1 + p2.' + p3; % check why p2 is requiring a transpose    
end