% This script symbolically computes the AGHF RHS for the double pendulum to
% be used to generate unit tests and verify math calculations

clc;
addpath("../../time_scaling_new_proto/folder_sym/");
addpath("../../time_scaling_new_proto/cheb_helper_functions/");
addpath("../../time_scaling_new_proto/double_pendulum_dynamics/");
addpath('../urdfs/pendulums/')
addpath('../../spectral/verify_N_pinnochio/')
addpath(genpath('../../AGHF_pinnochio/'))

urdf_filename = 'pen-2.urdf';

rng(134);
% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% choose Nt random configurations
Nt = 10;

% choose N random configurations
q = rand(model.NB, Nt);
qd = rand(model.NB, Nt);
qdd = rand(model.NB, Nt);
qddd = rand(model.NB, Nt);
k_num = rand(1) * 10;

%extract model info to pass to get_N
NB = model.NB;

%% Compare mass and coriolis matrices to see if URDF model matches symbolic model

[H_urdf,C_urdf] = HandC(model, q(:,1), qd(:,1));

H_sym = D_2link_Ac_cm(1,1,q(:,1));
C_qd = C_2link_Ac_cm(1, 1, q(:,1), qd(:,1))*qd(:,1);
g = G_2link_Ac_cm(1, 1, q(:,1));
C_sym = C_qd+g;

% compute errors between dynamics to verify that symbolic system matches
% urdf

err_H = H_sym - H_urdf;
err_C = C_sym - C_urdf;

if norm(err_C) > 1e-6 || norm(err_H) > 1e-6
    warning('URDF dyanmics and symbolic dynamics are not the same. This is not a fair comparison')
end

jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

%% Use matalb symbolic toolbox to compute the AGHF RHS symbolically
Nact = 2;
m_v = 1;
l_v = 1;

q_sym = sym('q_s', [model.NB, 1], 'real');
qd_sym = sym('qd_s', [model.NB, 1], 'real');
x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');
xmax_s = sym('x_max', [2*NB, 1], 'real');
u_s = sym('u', [NB, 1], 'real');
ud_s = sym('u_d', [NB, 1], 'real');
udd_s = sym('u_dd', [NB, 1], 'real');

% now we want to compute d/dt of pL_pxd
% for that we will create symbols that are functions of time
syms t 'real';

X_t = sym(zeros(2 * NB, 1));
Xd_t = sym(zeros(2 * NB, 1));
Xdd_t = sym(zeros(2 * NB, 1));
% Make the symbols functions of time
for ii = 1 : 2 * NB
    X_t(ii) = str2sym(['x', num2str(ii), '(t)']);
    Xd_t(ii) = str2sym(['xd', num2str(ii), '(t)']);
    Xdd_t(ii) = str2sym(['xdd', num2str(ii), '(t)']);
end
assumeAlso(X_t, 'real')
assumeAlso(Xd_t, 'real')
assumeAlso(Xdd_t, 'real')

% diff_vars contains symbolic variables that will be
% produced when we differentiate pL_pxd by time
diff_vars = [];
for ii = 1 : 2 * NB
    diff_vars = [diff_vars; diff(X_t(ii), t)];
end
for ii = 1 : 2 * NB
    diff_vars = [diff_vars; diff(Xd_t(ii), t)];
end
diff_vars = [diff_vars; X_t; Xd_t; Xdd_t];

% new_vars containts variables that will be used
% to replace diff_vars. For example, diff(x1(t), t)
% will be replaced by xd(1)
new_vars = [xd_s; xdd_s; x_s; xd_s; xdd_s];

syms k_s real
G_diag = blkdiag(diag(k_s*ones(NB,1)),diag(ones(NB,1)));

% Use matlab symbolic toolbox to get symbolic versions of the dynamics
H_s = D_2link_Ac_cm(1, 1, x_s(1:NB));
Ce_s = C_2link_Ac_cm(1, 1, x_s(1:NB), x_s(NB+1:2*NB));
g_s = G_2link_Ac_cm(1, 1, x_s(1:NB));
C_s = Ce_s * x_s(NB+1:2*NB) + g_s;

% Use time scaling factor a_s to derive F and F_d
syms a_s real
Fd = simplify([(1/a_s) .* x_s((NB+1):end); (1/a_s) .* (H_s\(-C_s))]);

F_bar_inv = blkdiag(eye(NB), a_s .* H_s);

% compute G
G = F_bar_inv' * G_diag * F_bar_inv;

% compute L
G_inv = inv(G);
L = (xd_s-Fd).'*G*(xd_s-Fd);

% Compute G^{-1} * dL/dx
pL_px = jacobian(L,x_s).';
Ginv_pL_px = G_inv * pL_px;

% Compute G^{-1} * ( d (dL/dxd) / dt )
dL_dxd = jacobian(L, xd_s).';
dL_dxd = subs(dL_dxd, [x_s; xd_s], [X_t; Xd_t]);
d_dt_dL_dxd_t = diff(dL_dxd, t); % this line was missing
% replace back with the symbols that correspond to the diff(.)
d_dt_dL_dxd  = subs(d_dt_dL_dxd_t, diff_vars, new_vars);
Ginv_d_dt_dL_dxd = G_inv * d_dt_dL_dxd;

% Compute whole AGHF RHS
AGHF_RHS = Ginv_d_dt_dL_dxd - Ginv_pL_px;

% generate function that you can evaluate at various points
% AGHF_RHS_func = matlabFunction(AGHF_RHS, "Vars", {k_s, x_s, xd_s, xdd_s});
% Ginv_d_dt_dL_dxd_func = matlabFunction(Ginv_d_dt_dL_dxd, "Vars", {k_s, x_s, xd_s, xdd_s});
% Ginv_pL_px_func = matlabFunction(Ginv_pL_px, "Vars", {k_s, x_s, xd_s, xdd_s});
AGHF_RHS_func = matlabFunction(AGHF_RHS, "Vars", {k_s, a_s, x_s, xd_s, xdd_s});

matlabFunction(AGHF_RHS, "Vars", {k_s, a_s, x_s, xd_s, xdd_s}, 'File', 'AGHF_rhs_func.m');

Ginv_d_dt_dL_dxd_func = matlabFunction(Ginv_d_dt_dL_dxd, "Vars", {k_s, a_s, x_s, xd_s, xdd_s});
Ginv_pL_px_func = matlabFunction(Ginv_pL_px, "Vars", {k_s, a_s, x_s, xd_s, xdd_s});

%% Generate test cases to unit test with
num_tests = 1000;
test_X = rand(2*NB, num_tests);
test_Xd = rand(2*NB, num_tests);
test_Xdd = rand(2*NB, num_tests);
test_k = rand(1, num_tests) .* 1e5;
% a: Time scaling factor ranging from [0.1, 10]
% test_a = rand(1, num_tests) .* 9.9 + 0.1;
test_a = ones(num_tests);
% test_a_reverse=1./test_a;
AGHF_RHS_res = zeros(2*NB, num_tests);

% for ii = 1 : num_tests
%     RHS_eval = AGHF_RHS_func(test_k(ii), test_X(:, ii), test_Xd(:, ii), test_Xdd(:, ii));
%     AGHF_RHS_res(:, ii) = RHS_eval;
% end

for ii = 1 : num_tests
    % RHS_eval = AGHF_RHS_func(test_k(ii), test_a(ii), test_X(:, ii), test_Xd(:, ii), test_Xdd(:, ii));
    % test_a_reverse=1/test_a(ii);
    RHS_eval = timescaling_aghf_rhs_2link_arm_cm(test_X(:, ii), test_Xd(:, ii), test_Xdd(:, ii),test_k(ii), test_a(ii));
    AGHF_RHS_res(:, ii) = RHS_eval;
end

%% Save the data to mat files
data.test_X = test_X;
data.test_Xd = test_Xd;
data.test_Xdd = test_Xdd;
data.test_k = test_k;
data.test_a = test_a;
data.rhs_res = AGHF_RHS_res;
data.num_tests = num_tests;

save('../tests/matlab_files/data_aghf_double_pendulum_timescaling_one.mat', '-struct', 'data');

