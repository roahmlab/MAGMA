close all; clear; clc;

% -rw-rw-r-- 1 cesarch cesarch  36K May 10 13:10 digit_unconstrained_fixedarms.urdf
% -rw-rw-r-- 1 cesarch cesarch 8.6K May 10 13:10 articulated_tail_robot_revised.urdf 

% -rw-rw-r-- 1 cesarch cesarch 6.9K May 10 13:10 3bars.urdf3bars 
% -rw-rw-r-- 1 cesarch cesarch 8.6K May 10 13:10 articulated_tail_robot_revised.urdf 
% -rw-rw-r-- 1 cesarch cesarch  17K Mar 24 17:55 cassie_Lpinned.urdf
% -rw-rw-r-- 1 cesarch cesarch  17K Mar 24 17:55 digit_model_arm_fixed_left_pinned_simplified.urdf
% -rw-rw-r-- 1 cesarch cesarch  17K Mar 24 17:55 digit_model_arm_fixed_right_pinned_simplified.urdf
% -rw-rw-r-- 1 cesarch cesarch  36K May 10 13:10 digit_unconstrained_fixedarms.urdf
% -rw-rw-r-- 1 cesarch cesarch  33K May 10 13:10 hyq.urdf
% -rw-rw-r-- 1 cesarch cesarch  11K May 10 13:10 iiwa14.urdf
% -rw-rw-r-- 1 cesarch cesarch  12K May 10 13:10 kinova.urdf
% -rw-rw-r-- 1 cesarch cesarch 4.3K Mar 24 17:55 rabbit_pinned.urdf
% -rw-rw-r-- 1 cesarch cesarch  81K May 10 13:10 Strandbeest.urdf
% -rw-rw-r-- 1 cesarch cesarch 3.0K May 10 13:10 tail_robot.urdf


% urdf_filename = '/home/cesarch/repos/DRD/urdf/iiwa14.urdf';
% urdf_filename = '/home/cesarch/repos/DRD/urdf/3bars.urdf';
% urdf_filename = '/home/awdw/geo_roahm//DRD/urdf/kinova.urdf';
% ---- fails
% urdf_filename = '/home/cesarch/repos/DRD/urdf/articulated_tail_robot_revised.urdf'; 
% ---- fails gradient check
% urdf_filename = '/home/cesarch/repos/DRD/urdf/cassie_Lpinned.urdf';
% urdf_filename = '/home/awdw/geo_roahm/CesarCode/urdf_aghf/urdf/double_pendulum_v2.urdf';
FP_BASE = "/home/cesarramos/repos/AGHF";
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/single_pend_v1.urdf";
% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

%%
n = model.NB;
n
m = n; % fully actuated, I assumed this
lambda = 1;
G = eye(2*n+m, 2*n+m);
G(1:2*n, 1:2*n) = G(1:2*n, 1:2*n) * lambda;
B = eye(n, m);
ud = rand([m, 1]) * 1;
qdd = rand([n, 1]) * 1; % when cange 0 to 1 problems start
get_jacobian_grad_handle = @(y) get_jacobian_and_grad(y, ud, qdd, n, m, model, B, G);

%%
max_differences = gradientChecker(get_jacobian_grad_handle, [], ...
    1, -1*ones(2*n+m, 1)*1, 1*ones(2*n+m, 1)*1, 100, 1e-7);

%% helper function
function [L, pL_py] = get_jacobian_and_grad(y, ud, qdd, n, m, model, B, G)
    % ud : m x 1, time derivative of the control signal
    % qdd : n x 1, second time derivative of q
    % y = [q, qd, u], q nx1, qd nx1, u m x 1
    % z = [y; ydot]
    q = y(1 : n);
    qd = y(n+1 : 2*n);
    u = y(2*n + 1 : end);
    ydot = [qd; qdd; ud];

    [M, C, dM_dq, dC_dx] = differentiate_FDcrb(model, q, qd);
    % F_d = [qd; M\(B*u - C); zeros(m, 1)];
    F_d = zeros(2*n + m, 1);
    F_d(1 : n) = qd;
    F_d(n + 1 : 2 * n) = inv(M) * (B*u - C);
    L = (ydot - F_d).' * G * (ydot - F_d);

    pL_py_transpose = get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G);
    pL_py = pL_py_transpose';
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

function L = get_jacobian(y, ud, qdd, n, m, model, B, G)
    % ud : m x 1, time derivative of the control signal
    % qdd : n x 1, second time derivative of q
    % y = [q, qd, u], q nx1, qd nx1, u m x 1
    % z = [y; ydot]
    q = y(1 : n);
    qd = y(n+1 : 2*n);
    u = y(2*n + 1 : end);
    ydot = [qd; qdd; ud];

    [M, C, dMdq, dCdx] = differentiate_FDcrb(model, q, qd);
    F_d = [qd; inv(M)*(B*u - C); zeros(m, 1)];
    L = (ydot - F_d).' * G * (ydot - F_d);
end