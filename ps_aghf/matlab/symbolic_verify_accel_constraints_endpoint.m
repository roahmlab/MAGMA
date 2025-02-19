%% Paths
addpath(genpath('../../AGHF_pinnochio/differentiate/pinocchio'));
addpath(genpath('../../AGHF_pinnochio'));
addpath(genpath("../../pseudo_spectral/cheb_helper_functions/"));
addpath("../../pseudo_spectral/aghf_fn/");
addpath("../../pseudo_spectral/extract_controls/");
addpath(genpath('../../AGHF_comparisons/urdfs/'));
addpath('../../AGHF_pinnochio/differentiate/pinocchio');
addpath('../../k_hole/matlab/common/');
addpath('../../pseudo_spectral/NMT_single_pendulum_pino');
addpath('../../pseudo_spectral/NMT_double_pendulum_pino');
addpath('sym_generated/')
% Initialize States and chebychev differentiation matrix
clear;
clc;

NB = 2;
Nact = 2;
m_v = 1;
l_v = 1;
n_obstacles = 1;

q_s = sym('q_s', [NB, 1], 'real');
qd_s = sym('qd_s', [NB, 1], 'real');
qdd_s = sym('qdd_s', [NB, 1], 'real');

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');

% umax_s = sym('u_max', [NB, 1], 'real');
amax_s = sym('a_max', [NB,1], 'real');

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

%% Pseudospectral stuff

% Specify the number of pseudospectral nodes
p = 3;

% Get D matrices
chebnodes = (cos( pi * (0:p)/p))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,p); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative\

D_s = sym('D',size(D));
D2_s = sym('D2',size(D));

inter_ps_mat = sym(zeros([p-1, NB * 2]));
x0  = sym('x0',[2*NB, 1],'real');
xf  = sym('xf',[2*NB, 1],'real');

for i = 1:(p-1)
    sym_str = strcat('x',num2str(i),'_');
    inter_ps_mat(i,:) = sym(sym_str, [2*NB, 1],'real');
end

X_mat = [xf';flip(inter_ps_mat);x0'];

Xd_mat = D_s*X_mat;
Xdd_mat = D2_s*X_mat;

%% Computing barrier at node 0 derivative wrt Xi and Xdi
syms k k_cons real
syms step_fun_s
syms tt_diff_s

k_step = 50; % called c in my math notes

% symbolic and regular step_fun func
step_fun = @(tt,tt1) 0.5 + 0.5*tanh(k_step*(tt-tt1));
step_fun_s = 0.5 + 0.5*tanh(k_step*(tt_diff_s));

%constraint for lower bound of input constraints
b_low = @(x_accel, x_accel_min) k_cons * (x_accel_min - x_accel).^2 * step_fun(x_accel_min, x_accel);
b_up = @(x_accel, x_accel_max) k_cons * (x_accel - x_accel_max).^2 * step_fun(x_accel, x_accel_max);


% b_low = @(u,umin) k_cons*(umin - u).^2*step_fun(umin,u);

%constraint for upper bound of input constraints
% b_up = @(u,umax) k_cons*(u - umax).^2*step_fun(u,umax);

% calculate dynamics for node 0 and node f:
x0_ps = X_mat(end,:).';
xd0_ps = Xd_mat(end,:).';
xf_ps = X_mat(1,:).';
xdf_ps = Xd_mat(1,:).';

a0_ps = xd0_ps(NB+1:2*NB);
af_ps = xdf_ps(NB+1:2*NB);

% u_s = H_s * xd_s(NB+1:2*NB) + C_s;
% u0_ps = subs(u_s, [x_s; xd_s], [x0_ps; xd0_ps]);
% uf_ps = subs(u_s, [x_s; xd_s], [xf_ps; xdf_ps]);

cons_idx = [1, 2];

b0_ps = 0;
bf_ps = 0;

% b0_s = 0;
% bf_s = 0;

b_s = 0;
db_dxd_ana = sym(zeros(2*NB,1));

dg_dxd = [zeros(2,2); eye(2)];

for ii = 1:length(cons_idx)
     b0_ps = b0_ps + b_low(a0_ps(cons_idx(ii)), -amax_s(cons_idx(ii)));
     b0_ps = b0_ps + b_up(a0_ps(cons_idx(ii)), amax_s(cons_idx(ii)));

     bf_ps = bf_ps + b_low(af_ps(cons_idx(ii)), -amax_s(cons_idx(ii)));
     bf_ps = bf_ps + b_up(af_ps(cons_idx(ii)), amax_s(cons_idx(ii)));
     
     a_s = xd_s(NB+1:2*NB);
     
     b_s = b_s + b_low(a_s(cons_idx(ii)), -amax_s(cons_idx(ii)));
     b_s = b_s + b_up(a_s(cons_idx(ii)), amax_s(cons_idx(ii)));
    

%     b0_ps = b0_ps + k_cons * b_low(u0_ps(cons_idx(ii)), -umax_s(cons_idx(ii)));
%     b0_ps = b0_ps + b_up(u0_ps(cons_idx(ii)), umax_s(cons_idx(ii)));
%     
%     bf_ps = bf_ps + b_low(uf_ps(cons_idx(ii)), -umax_s(cons_idx(ii)));
%     bf_ps = bf_ps + b_up(uf_ps(cons_idx(ii)), umax_s(cons_idx(ii)));

      dS_dg = diff(step_fun_s, tt_diff_s);

      g_low = -amax_s(cons_idx(ii)) - a_s(cons_idx(ii));
      S_g_low = subs(step_fun_s, tt_diff_s, g_low);
      dS_dg_low = subs(dS_dg, tt_diff_s, g_low);
      dg_dxd_low = -1 * dg_dxd(:,cons_idx(ii));
      
      g_high = a_s(cons_idx(ii)) - amax_s(cons_idx(ii));
      S_g_high = subs(step_fun_s, tt_diff_s, g_high);
      dS_dg_high = subs(dS_dg, tt_diff_s, g_high);
      dg_dxd_high = 1 * dg_dxd(:,cons_idx(ii));
      
      db_dxd_ana = db_dxd_ana + k_cons * (dg_dxd_low * 2 * g_low * S_g_low + dg_dxd_low * dS_dg_low * g_low.^2);
      db_dxd_ana = db_dxd_ana + k_cons * (dg_dxd_high * 2 * g_high * S_g_high + dg_dxd_high * dS_dg_high * g_high.^2);
      
      
    
end

b0_ps_value_ps = double(subs(b0_ps, [D_s(end,:).'; amax_s; k_cons; X_mat(4,:).'; X_mat(3,:).'; X_mat(2,:).'; X_mat(1,:).'], ...
                                    [D(end,:).'; test_Amax(1,:).'; test_k_cons; test_X(4,:).'; test_X(3,:).'; test_X(2,:).'; test_X(1,:).']));
bf_ps_value_ps = double(subs(bf_ps, [D_s(1,:).'; amax_s; k_cons; X_mat(4,:).'; X_mat(3,:).'; X_mat(2,:).'; X_mat(1,:).'], ...
                                    [D(1,:).'; test_Amax(1,:).'; test_k_cons; test_X(4,:).'; test_X(3,:).'; test_X(2,:).'; test_X(1,:).']));
b0_ps_value = double(subs(b_s, [amax_s; k_cons; xd_s], [test_Amax(1,:).'; test_k_cons; test_Xd(4,:).']));

Xd_mat_subs = double(subs(Xd_mat, [D_s(1,:).'; D_s(2,:).'; D_s(3,:).'; D_s(4,:).'; X_mat(1,:).'; X_mat(2,:).'; X_mat(3,:).'; X_mat(4,:).'], ...
                                  [D(1,:).'; D(2,:).'; D(3,:).'; D(4,:).'; test_X(1,:).'; test_X(2,:).'; test_X(3,:).'; test_X(4,:).']));

                              
% taking barrier derivative w respect to x1, x2
x1_ps = X_mat(end-1,:).';
x2_ps = X_mat(end-2,:).';
db0_dx1_s = jacobian(b0_ps, x1_ps).';
db0_dx2_s = jacobian(b0_ps, x2_ps).';
dbf_dx1_s = jacobian(bf_ps, x1_ps).';
dbf_dx2_s = jacobian(bf_ps, x2_ps).';

% analytical stuff
db_dxd_s = jacobian(b_s, xd_s).';
% replace with ps nodes
db0_dxd0_s = subs(db_dxd_s, [xd_s], [xd0_ps]);
dxd0_dx1_s = jacobian(xd0_ps, x1_ps);

db0_dx1_ana = dxd0_dx1_s * db0_dxd0_s;
simplify(db0_dx1_ana - db0_dx1_s)


db0_dxd_subs = double(subs(db_dxd_s, [amax_s; k_cons; xd_s], ...
                                    [test_Amax(1,:).'; test_k_cons; test_Xd(4,:).']));
                                
dbf_dxd_subs = double(subs(db_dxd_s, [amax_s; k_cons; xd_s], ...
                                    [test_Amax(1,:).'; test_k_cons; test_Xd(1,:).']));
                                
% db_xd_subs_ps = double(subs())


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
AGHF_RHS = (Ginv_d_dt_dL_dxd - Ginv_pL_px);

% generate function that you can evaluate at various points
AGHF_RHS_func = matlabFunction(AGHF_RHS, "Vars", {k, x_s, xd_s, xdd_s});



%%

num_tests = 2;

test_Amax = ones(num_tests + 2, NB);
test_X = rand(num_tests + 2, 2 * NB);
test_Xd = D * test_X;
test_Xdd = D2 * test_X;

%%

test_Amax = test_Amax * 0.1;

test_k_cons = 50000;
test_k = 50000;

AGHF_RHS_res = zeros(2, 2 * NB);

endpoint_penalty_1 = -G_inv * (db0_dx1_s + dbf_dx1_s);
endpoint_penalty_2 = -G_inv * (db0_dx2_s + dbf_dx2_s);

AGHF_RHS_res_no_endpoint(1,:) = AGHF_RHS_func(test_k, test_X(3,:).', test_Xd(3,:).', test_Xdd(3,:).');
AGHF_RHS_res_no_endpoint(2,:) = AGHF_RHS_func(test_k, test_X(2,:).', test_Xd(2,:).', test_Xdd(2,:).');

AGHF_RHS_res(1,:) = AGHF_RHS_func(test_k, test_X(3,:).', test_Xd(3,:).', test_Xdd(3,:).') + ...
                    double(subs(endpoint_penalty_1, [D_s(1,:).'; D_s(end,:).'; k_cons; amax_s; X_mat(end,:).'; X_mat(3,:).'; x_s; X_mat(2,:).'; X_mat(1,:).'], [D(1,:).'; D(end,:).'; test_k_cons; test_Amax(1,:).'; test_X(4,:).'; test_X(3,:).'; test_X(3,:).'; test_X(2,:).'; test_X(1,:).']));
                
AGHF_RHS_res(2,:) = AGHF_RHS_func(test_k, test_X(2,:).', test_Xd(2,:).', test_Xdd(2,:).') + ...
                    double(subs(endpoint_penalty_2, [D_s(1,:).'; D_s(end,:).'; k_cons; amax_s; X_mat(end,:).'; X_mat(3,:).'; x_s; X_mat(2,:).'; X_mat(1,:).'], [D(1,:).'; D(end,:).'; test_k_cons; test_Amax(4,:).'; test_X(4,:).'; test_X(3,:).'; test_X(2,:).'; test_X(2,:).'; test_X(1,:).']));

fp_data = "../tests/matlab_files/data_aghf_accel_limits_endpoint_penalty.mat";
save(fp_data, "num_tests", "test_k", "test_k_cons", "test_Amax", "test_X", "test_Xd", "test_Xdd", "D", "D2", "AGHF_RHS_res", "AGHF_RHS_res_no_endpoint");

