clear; close all; clc;

X0 = [pi/2 0 0 0 0 0]'; %initial value
Xf = [0 -pi/2 0 0 0 0]'; %final value
T = 1; %total time
N = 200; % grids of x vs t (time)
Ns =200; % grids of x vs s (evolution of curve)
smax = 100; % max value of s
tstack = linspace(0,T,N);          
s = [0 logspace(-4,log10(smax),Ns-1)];
k = 50000;

% arm params
m1 = 1;
m2 = 1;
l1 = 1;
l2 = 1;
g = 9.81;

%ode params and solve AGHF
opts = odeset('AbsTol',1e-2);
m = 0;
tic
sol = pdepe(m, ...
    @(t, s, x, DxDt) pde_func_double_pend(t, s, x, DxDt, k, m1, m2, l1, l2, g),...
    @(t) pdexic_2linkarm(t,X0,Xf,T),...
    @(tl,xl,tr,xr,s) pdexbc_2linkarm(tl,xl,tr,xr,s,X0,Xf),tstack,s,opts);

function [c, f, a] = pde_func_double_pend(t, s, x, DxDt, k, m1, m2, l1, l2, g)
    q = x(1 : 2);
    qd = x(3: 4);
    u = x(5 : end);

    [H, C, B] = double_pendulum(l1, l2, m1, m2, x(1 : 4), g);
    qdd = H \ (B*u - C);
    Fd = [qd; qdd; zeros(2, 1)];

    yd = DxDt;
    G = diag([k, k, k, k, 1, 1]);

    % lagrangian derivatives
    dL_dyd = G * (yd - Fd);

    % pL_py = get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G)

end

%% helper functions
function [H, C, B] = double_pendulum(l1, l2, m1, m2, x, g)
    % x = [q1, q2, qd_1, qd_2]
    % g: gravity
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

function pL_py = get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G)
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
    % z2_2 = Minv * dC_dy;
    z2_2 = M \ dC_dy;
    % z2_1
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
    % z1_2 = Minv * B * pu_py;
    z1_2 = M \ (B * pu_py);

    % Z
    z1 = z1_1 + z1_2;
    Z = z1 - z2;
    pF_d_py(n+1 : 2 * n, :) = Z;

    % now the other components to obtain pL_py, L the lagrangian
    F_d = zeros(2*n + m, 1);
    F_d(1 : n) = qd;
    % F_d(n+1 : 2 * n) = Minv * (B*u - C);
    F_d(n+1 : 2 * n) = M \ (B*u - C);
    
    y_dot = [qd; qdd; ud];
    p1 = (pF_d_py.') * G * F_d;
    p2 = (F_d.') * G * pF_d_py;
    p2 = p2.';
    p3 = -2 * (pF_d_py.') * G * y_dot;
    
    pL_py = p1 + p2 + p3; % check why p2 is requiring a transpose    
end