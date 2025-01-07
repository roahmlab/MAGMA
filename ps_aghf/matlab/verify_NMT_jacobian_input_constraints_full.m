close all;
clear all;

%%
addpath('sym_generated/');

%% Parameters of the dynamical system
NB = 2;
Nact = 2;
m_v = 1;
l_v = 1;

%% Symbolic variables
q_s = sym('q_s', [NB, 1], 'real');
qd_s = sym('qd_s', [NB, 1], 'real');
qdd_s = sym('qdd_s', [NB, 1], 'real');
qddd_s = sym('qddd_s', [NB, 1], 'real');

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');

umax_s = sym('u_max', [NB, 1], 'real');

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

%% Generate symbolic componenets of the AGHF equation ( G, Lagrangian, etc )
syms k real
G_diag = blkdiag(diag(k*ones(NB,1)),diag(ones(NB,1)));

H_func = @(q) D_2link_Ac_cm(m_v, l_v, q);
Ce_func = @(q, qd) C_2link_Ac_cm(m_v, l_v, q, qd);
g_func = @(q) G_2link_Ac_cm(m_v, l_v, q);

H_s = H_func(x_s(1:NB));
Ce_s = Ce_func(x_s(1:NB), x_s(NB+1:2*NB));
g_s = g_func(x_s(1:NB));
C_s = Ce_s * x_s(NB+1:2*NB) + g_s;

Fd = simplify([x_s((NB+1):end); H_s\(-C_s)]);

F_bar_inv = blkdiag(eye(NB), H_s);
G = F_bar_inv' * G_diag * F_bar_inv;

%% Compute D_dot and C_dot symbolically, get dD_dq and dC_dq along the way
dH_dq = sym(zeros([NB,NB,NB]));
H_dot = sym(zeros([NB,NB]));

for i = 1:length(x_s(1:NB))
    dH_dq(:,:,i) = diff(H_s, x_s(i));
    H_dot = H_dot + dH_dq(:,:,i)*xd_s(i);
end

dC_dxp1 = jacobian(C_s, x_s(1:NB));
dC_dxp2 = jacobian(C_s, x_s(NB+1:2*NB));

C_dot = dC_dxp1*xd_s(1:NB) + dC_dxp2*xd_s(NB+1:2*NB);

%% Build constraint penalty function

syms k_cons
syms step_fun_s
syms tt_diff_s

k_step = 50; % called "c" in my math notes, shows how closely to the unit step function the function should act k_step

% symbolic and regular step_fun func
step_fun = @(tt,tt1) 0.5 + 0.5*tanh(k_step*(tt-tt1));
step_fun_s = 0.5 + 0.5*tanh(k_step*(tt_diff_s));

%constraint for lower bound of input constraints
b_low = @(u,umin) k_cons*(umin - u).^2*step_fun(umin,u);

%constraint for upper bound of input constraints
b_up = @(u,umax) k_cons*(u - umax).^2*step_fun(u,umax);

% calculate dynamics (u):
u_s = H_s * xd_s(NB+1:2*NB) + C_s;

%% Build b

cons_idx = [1, 2];

b = 0;

for ii = 1:length(cons_idx)
    b = b + b_low(u_s(cons_idx(ii)), - umax_s(cons_idx(ii)));
    b = b + b_up(u_s(cons_idx(ii)), umax_s(cons_idx(ii)));
end

L = (xd_s-Fd).'*G*(xd_s-Fd);
L_cons  = L + b;

%% Building symbolic RHS jacobian (dx)

dL_dxd_sym = jacobian(L, xd_s).';
dL_dx_sym = jacobian(L, x_s).';

db_dxd_sym = jacobian(b, xd_s).';
db_dx_sym = jacobian(b, x_s).';

dLcons_dxd_sym = jacobian(L_cons, xd_s).';
dLcons_dx_sym = jacobian(L_cons, x_s).';

dLcons_dxd_sym_f = subs(dLcons_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
d_dt_dLcons_dxd_sym_f = diff(dLcons_dxd_sym_f, t);
d_dt_dLcons_dxd_sym = subs(d_dt_dLcons_dxd_sym_f, diff_vars, new_vars);

dL_dxd_sym_f = subs(dL_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
d_dt_dL_dxd_sym_f = diff(dL_dxd_sym_f, t);
d_dt_dL_dxd_sym = subs(d_dt_dL_dxd_sym_f, diff_vars, new_vars);

db_dxd_sym_f = subs(db_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
d_dt_db_dxd_sym_f = diff(db_dxd_sym_f, t);
d_dt_db_dxd_sym = subs(d_dt_db_dxd_sym_f, diff_vars, new_vars);

G_inv = inv(G);

AGHF_RHS_p1 = G_inv * d_dt_dLcons_dxd_sym;
AGHF_RHS_p2 = G_inv * dLcons_dx_sym;

AGHF_RHS = AGHF_RHS_p1 - AGHF_RHS_p2;

d_dx_AGHF_RHS_sym = jacobian(AGHF_RHS, x_s);

%% Building analytical AGHF jacobian (dx)

AGHF_RHS_no_barr = G_inv * d_dt_dL_dxd_sym - G_inv * dL_dx_sym;
dOmega_dx_temp = jacobian(AGHF_RHS_no_barr, x_s);

barrier_contribution = d_dt_db_dxd_sym - db_dx_sym;
d_barrier_contribution_dx = jacobian(barrier_contribution, x_s);

dG_inv_dxp1 = sym(zeros([2*NB,2*NB,2*NB]));
dG_inv_dxp1_m_db_dx = sym(zeros([2*NB,2*NB]));

for i = 1:2*NB
    dG_inv_dxp1(:,:,i) = diff(G_inv,x_s(i));
    dG_inv_dxp1_m_db_dx(:,i) = dG_inv_dxp1(:,:,i) * (barrier_contribution);
end

d_dx_AGHF_RHS_ana = dOmega_dx_temp + G_inv * d_barrier_contribution_dx + dG_inv_dxp1_m_db_dx;

%% verify AGHF jacobian (dx)
simplify(d_dx_AGHF_RHS_ana - d_dx_AGHF_RHS_sym)

%% save data for unit testing

fp_d_dx_AGHF_RHS = "sym_generated/get_d_dx_AGHF_RHS.m";
d_dx_AGHF_RHS_func = matlabFunction(d_dx_AGHF_RHS_sym, "Vars", {k, k_cons, umax_s, x_s, xd_s, xdd_s}, "File", fp_d_dx_AGHF_RHS);

%%
num_tests = 1000;
test_X = rand(2*NB, num_tests);
test_Xd = rand(2*NB, num_tests);
test_Xdd = rand(2*NB, num_tests);
test_Umax = zeros(NB, num_tests);
test_Umax(1,:) = 18;
test_Umax(2,:) = 3.5;
test_k_cons = 50000;
test_k = 50000;

d_dx_AGHF_RHS_res = zeros(2*NB,2*NB,num_tests);

for ii = 1:num_tests
    d_dx_AGHF_RHS_res(:,:,ii) = d_dx_AGHF_RHS_func(test_k, test_k_cons, test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
end

%% save unit testing data

fp_data_d_dx_AGHF_RHS = "../tests/matlab_files/data_aghf_d_dx_AGHF_RHS.mat";
save(fp_data_d_dx_AGHF_RHS, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dx_AGHF_RHS_res");

%% Building symbolic AGHF RHS jacobian (dxd)

d_dxd_AGHF_RHS_sym = jacobian(AGHF_RHS, xd_s);

%% Building analytical AGHF RHS jacobian (dxd)

dOmega_dxd_temp = jacobian(AGHF_RHS_no_barr, xd_s);
d_barrier_contribution_dxd = jacobian(barrier_contribution, xd_s);

d_dxd_AGHF_RHS_ana = dOmega_dxd_temp + G_inv * d_barrier_contribution_dxd;

%% verify AGHF jacobian (dxd)
simplify(d_dxd_AGHF_RHS_sym - d_dxd_AGHF_RHS_ana)

%% save data for unit testing
fp_d_dxd_AGHF_RHS = "sym_generated/d_dxd_AGHF_RHS.m";
d_dxd_AGHF_RHS_func = matlabFunction(d_dxd_AGHF_RHS_sym, "Vars", {k, k_cons, umax_s, x_s, xd_s, xdd_s}, "File", fp_d_dxd_AGHF_RHS);


%%

d_dxd_AGHF_RHS_res = zeros(2*NB,2*NB,num_tests);

for ii = 1:num_tests
    d_dxd_AGHF_RHS_res(:,:,ii) = d_dxd_AGHF_RHS_func(test_k, test_k_cons, test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
end

%% save unit testing data
fp_data_d_dxd_AGHF_RHS = "../tests/matlab_files/data_aghf_d_dxd_AGHF_RHS.mat";
save(fp_data_d_dxd_AGHF_RHS, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dxd_AGHF_RHS_res");

%% Building symbolic AGHF RHS jacobian (dxdd)

d_dxdd_AGHF_RHS_sym = jacobian(AGHF_RHS, xdd_s);

%% Building analytical AGHF RHS jacobian (dxdd)

dOmega_dxdd_temp = jacobian(AGHF_RHS_no_barr, xdd_s);
d_barrier_contribution_dxdd = jacobian(barrier_contribution, xdd_s);

d_dxdd_AGHF_RHS_ana = dOmega_dxdd_temp + G_inv * d_barrier_contribution_dxdd;

%% verify AGHF jacobian (dxdd)
simplify(d_dxdd_AGHF_RHS_sym - d_dxdd_AGHF_RHS_ana)

%% save data for unit testing
fp_d_dxdd_AGHF_RHS = "sym_generated/get_d_dxdd_AGHF_RHS.m";
d_dxdd_AGHF_RHS_func = matlabFunction(d_dxdd_AGHF_RHS_sym, "Vars", {k_cons, umax_s, x_s, xd_s}, "File", fp_d_dxdd_AGHF_RHS);
%%
d_dxdd_AGHF_RHS_p2 = G_inv * d_barrier_contribution_dxdd;
fp_d_dxdd_AGHF_RHS_p2 = "sym_generated/get_d_dxdd_AGHF_RHS_p2.m";
d_dxdd_AGHF_RHS_p2_func = matlabFunction(d_dxdd_AGHF_RHS_p2, "Vars", {k_cons, umax_s, x_s, xd_s}, "File", fp_d_dxdd_AGHF_RHS_p2);
%%
G_inv_func = matlabFunction(G_inv, "Vars", {k, x_s});
%%
d_barrier_contribution_dxdd_func = matlabFunction(d_barrier_contribution_dxdd, "Vars", {k_cons, umax_s, x_s, xd_s});
%%
d_dxdd_AGHF_RHS_res = zeros(2*NB,2*NB,num_tests);
d_dxdd_AGHF_RHS_p2_res = zeros(2*NB,2*NB,num_tests);
G_inv_res = zeros(2*NB,2*NB, num_tests);
d_barrier_contribution_dxdd_res = zeros(2*NB,2*NB,num_tests);

for ii = 1:num_tests
    d_dxdd_AGHF_RHS_res(:,:,ii) = d_dxdd_AGHF_RHS_func(test_k_cons, test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
    d_dxdd_AGHF_RHS_p2_res(:,:,ii) = d_dxdd_AGHF_RHS_p2_func(test_k_cons, test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
    G_inv_res(:,:,ii) = G_inv_func(test_k, test_X(:,ii));
    d_barrier_contribution_dxdd_res(:,:,ii) = d_barrier_contribution_dxdd_func(test_k_cons, test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
end

%% save unit testing data

fp_data_d_dxdd_AGHF_RHS = "../tests/matlab_files/data_aghf_d_dxdd_AGHF_RHS.mat";
save(fp_data_d_dxdd_AGHF_RHS, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dxdd_AGHF_RHS_res");

%%
fp_data_d_dxdd_AGHF_RHS_p2 = "../tests/matlab_files/data_aghf_d_dxdd_AGHF_RHS_p2.mat";
save(fp_data_d_dxdd_AGHF_RHS_p2, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dxdd_AGHF_RHS_p2_res");
%%
fp_data_G_inv = "../tests/matlab_files/data_aghf_G_inv.mat";
save(fp_data_G_inv, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "G_inv_res");
%%
fp_data_d_barrier_contribution_dxdd = "../tests/matlab_files/data_aghf_d_barrier_contribution_dxdd.mat";
save(fp_data_d_barrier_contribution_dxdd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_barrier_contribution_dxdd_res");

%%
u_f = subs(u_s, [x_s; xd_s], [X_t; Xd_t]);
du_dt_f = diff(u_f, t);
du_dt = subs(du_dt_f, diff_vars, new_vars);

d_dxdd_du_dt = jacobian(du_dt, xdd_s).';
d_dxdd_du_dt_func = matlabFunction(d_dxdd_du_dt, "Vars", {x_s});

%%
d_dxdd_du_dt_res = zeros(2*NB,NB,num_tests);

for ii = 1:num_tests
    d_dxdd_du_dt_res(:,:,ii) = d_dxdd_du_dt_func(test_X(:,ii));
end

%%
fp_data_d_dxdd_du_dt = "../tests/matlab_files/data_aghf_d_dxdd_du_dt.mat";
save(fp_data_d_dxdd_du_dt, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dxdd_du_dt_res");