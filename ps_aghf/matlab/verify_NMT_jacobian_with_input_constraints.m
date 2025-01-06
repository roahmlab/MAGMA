% generate the AGHF dynamics for the double pendulum
% with constraints on all the input
% constraints formulation b(x) = k_cons * (g(u)^2) * S(g(u))
% NOTE: this is mostly a copy of
% /AGHF/symbolic_math_AGHF/symbolic_verify_NM_cons.mlx
% ("NM" in the name is a misnomer, it is actually NMT)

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
ddH_ddq = sym(zeros([NB,NB,NB,NB]));

for i = 1:length(x_s(1:NB))
    dH_dq(:,:,i) = diff(H_s, x_s(i));
    H_dot = H_dot + dH_dq(:,:,i)*xd_s(i);
end

for i = 1:length(x_s(1:NB))
    ddH_ddq(:,:,:,i) = diff(dH_dq, x_s(i));
end

dC_dxp1 = jacobian(C_s, x_s(1:NB));
dC_dxp2 = jacobian(C_s, x_s(NB+1:2*NB));

C_dot = dC_dxp1*xd_s(1:NB) + dC_dxp2*xd_s(NB+1:2*NB);


dCdot_dxp1 = jacobian(C_dot,x_s(1:NB))';
dCdot_dxp2 = jacobian(C_dot,x_s(NB+1:2*NB))';

dCdot_dx = [dCdot_dxp1; dCdot_dxp2];

dCdot_dxdp1 = jacobian(C_dot, xd_s(1:NB))';
dCdot_dxdp2 = jacobian(C_dot, xd_s(NB+1:2*NB))';

dCdot_dxd = [dCdot_dxdp1; dCdot_dxdp2];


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

%% Building barrier b

cons_idx = [1, 2];

b = 0;

for ii = 1:length(cons_idx)
    
    b = b + b_low(u_s(cons_idx(ii)), - umax_s(cons_idx(ii)));
    b = b + b_up(u_s(cons_idx(ii)), umax_s(cons_idx(ii)));
    
end

%% computing u-related derivatives

du_dx = jacobian(u_s, x_s).';
du_dxd = [zeros(NB,NB); H_s];
du_dt = H_dot * xd_s(NB+1:2*NB) + H_s * xdd_s(NB+1:2*NB) + C_dot;
d_dt_du_dxd = [zeros(NB,NB); H_dot];

ddu_ddx = sym(zeros(2*NB,NB,2*NB));
d_dxd_du_dx = sym(zeros(2*NB,NB,2*NB));

for ii = 1:length(x_s(1:NB))
    ddu_ddx(:,ii,:) = jacobian(du_dx(:,ii), x_s);
    d_dxd_du_dx(:,ii,:) = jacobian(du_dx(:,ii), xd_s);
end

%% computing C, H derivatives, get other u derivatives along the way

dH_dx = sym(zeros(NB,NB,2*NB));
dHdot_dx = sym(zeros(NB,NB,2*NB));
dHdot_dxd = sym(zeros(NB,NB,2*NB));

d_dx_du_dt_term_1 = sym(zeros(NB,1,2*NB));
d_dx_du_dt_term_2 = sym(zeros(NB,1,2*NB));

d_dxd_du_dt_term_1 = sym(zeros(NB,1,2*NB));
dxdp2_dxd = sym(zeros(NB,1,2*NB));
dxdp2_dxd(:,:,NB+1:2*NB) = eye(NB);

for ii = 1:length(x_s(1:NB))
    dH_dx(:,:,ii) = dH_dq(:,:,ii); % rest are zeros
end

for ii = 1:length(x_s(1:NB))
    slice = zeros(NB,NB);
    for i = 1:length(x_s(1:NB))
        slice = slice + squeeze(ddH_ddq(:,ii,:,i)) * xd_s(i);
    end
    dHdot_dx(:,ii,1:NB) = slice;
end

dHdot_dxd(:,:,1:NB) = dH_dq;

for i = 1:length(x_s)
    d_dx_du_dt_term_1(:,:,i) = dHdot_dx(:,:,i) * xd_s(NB+1:2*NB);
    d_dx_du_dt_term_2(:,:,i) = dH_dx(:,:,i) * xdd_s(NB+1:2*NB);
    
    d_dxd_du_dt_term_1(:,:,i) = dHdot_dxd(:,:,i) * xd_s(NB+1:2*NB) + H_dot * dxdp2_dxd(:,:,i);
end

d_dx_du_dt = squeeze(d_dx_du_dt_term_1)' + squeeze(d_dx_du_dt_term_2)' + dCdot_dx;
d_dxd_du_dt = squeeze(d_dxd_du_dt_term_1)' + dCdot_dxd;
d_dxdd_du_dt = [zeros(NB,NB); H_s];


%%
du_dq_temp = jacobian(u_s, x_s(1:NB)).';
du_dv_temp = jacobian(u_s, x_s(NB+1:2*NB)).';
d_dv_du_dq = sym(zeros(NB,NB,NB));
d_dq_du_dv = sym(zeros(NB,NB,NB));
d_dq_du_dq = sym(zeros(NB,NB,NB));

for ii = 1:length(x_s(1:NB))
    d_dv_du_dq(:,ii,1:NB) = jacobian(du_dq_temp(:,ii), x_s(NB+1:2*NB));
    d_dq_du_dv(:,ii,:) = jacobian(du_dv_temp(:,ii), x_s(1:NB));
    
end

for ii = 1:length(x_s(1:NB))
    
    d_dq_du_dq(:,:,ii) = diff(du_dq_temp, x_s(ii));
end
%du_dx_temp = jacobian(u_s, x_s(1:NB)).';

%%
fp_ddu_ddq = "sym_generated/get_ddu_ddq.m";
ddu_ddq_func = matlabFunction(d_dq_du_dq, "Vars", {x_s, xd_s}, "File", fp_ddu_ddq);


%%
du_dq_func = matlabFunction(du_dq_temp, "Vars", {x_s, xd_s});

%% storing things for testing

fp_dHdot_dx = "sym_generated/get_dHdot_dx.m";
dHdot_dx_func = matlabFunction(dHdot_dx, "Vars", {x_s, xd_s}, "File", fp_dHdot_dx);

fp_ddH_ddq = "sym_generated/get_ddH_ddq.m";
ddH_ddq_func = matlabFunction(ddH_ddq, "Vars", {x_s}, "File", fp_ddH_ddq);

%%
d_dx_dt_dg_dxd_test = sym(zeros(2*NB,2*NB));

for i = 1:length(cons_idx)
    %d_dx_dt_dg_dxd_test(NB+1:2*NB,:) =  d_dx_dt_dg_dxd_test(NB+1:2*NB,:) + (-1) * squeeze(dHdot_dx(:,cons_idx(i),:));
    d_dx_dt_dg_dxd_test(NB+1:2*NB,:) =  d_dx_dt_dg_dxd_test(NB+1:2*NB,:) + (1) * squeeze(dHdot_dx(:,cons_idx(i),:));
end

fp_d_dx_dt_dg_dxd = "sym_generated/get_d_dx_dt_dg_dxd.m";
d_dx_dt_dg_dxd_test_func = matlabFunction(d_dx_dt_dg_dxd_test, "Vars", {x_s, xd_s}, "File", fp_d_dx_dt_dg_dxd);
%%

fp_jac_term_1 = "sym_generated/get_jac_term_1.m";
jac_term_1_func = matlabFunction(jac_term_1, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_1);

%%

fp_dH_dx = "sym_generated/get_dH_dx.m";
dH_dx_func = matlabFunction(dH_dx, "Vars", {x_s}, "File", fp_dH_dx);


%%

d_dx_dg_dxd_test = sym(zeros(2*NB,2*NB));

for i = 1:length(cons_idx)
    %d_dx_dt_dg_dxd_test(NB+1:2*NB,:) =  d_dx_dt_dg_dxd_test(NB+1:2*NB,:) + (-1) * squeeze(dHdot_dx(:,cons_idx(i),:));
    d_dx_dg_dxd_test(NB+1:2*NB,:) =  d_dx_dg_dxd_test(NB+1:2*NB,:) + (1) * squeeze(dH_dx(:,cons_idx(i),:));
end

fp_d_dx_dg_dxd = "sym_generated/get_d_dx_dg_dxd.m";
d_dx_dg_dxd_test_func = matlabFunction(d_dx_dg_dxd_test, "Vars", {x_s}, "File", fp_d_dx_dg_dxd);
%%
d_dxd_dg_dx_test = sym(zeros(2*NB,2*NB));

for i = 1:length(cons_idx)
    d_dxd_dg_dx_test = d_dxd_dg_dx_test + (1) * squeeze(d_dxd_du_dx(:,i,:));
end

fp_d_dxd_dg_dx = "sym_generated/get_d_dxd_dg_dx.m";
d_dxd_dg_dx_test_func = matlabFunction(d_dxd_dg_dx_test, "Vars", {x_s}, "File", fp_d_dxd_dg_dx);


%%
fp_d_dx_du_dt = "sym_generated/get_d_dx_du_dt.m";
d_dx_du_dt_func = matlabFunction(d_dx_du_dt, "Vars", {x_s, xd_s, xdd_s}, "File", fp_d_dx_du_dt);
d_dx_du_dt_term_2_func = matlabFunction(squeeze(d_dx_du_dt_term_2), "Vars", {x_s, xdd_s});



%%

fp_jac_term_2 = "sym_generated/get_jac_term_2.m";
jac_term_2_func = matlabFunction(jac_term_2, "Vars", {umax_s, x_s, xd_s, xdd_s}, "File", fp_jac_term_2);

%%
fp_jac_term_3 = "sym_generated/get_jac_term_3.m";
jac_term_3_func = matlabFunction(jac_term_3, "Vars", {umax_s, x_s, xd_s, xdd_s}, "File", fp_jac_term_3);


%%
fp_jac_term_4 = "sym_generated/get_jac_term_4.m";
jac_term_4_func = matlabFunction(jac_term_4, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_4);

%%
fp_jac_term_5 = "sym_generated/get_jac_term_5.m";
jac_term_5_func = matlabFunction(jac_term_5, "Vars", {umax_s, x_s, xd_s, xdd_s}, "File", fp_jac_term_5);

%%

fp_jac_term_6 = "sym_generated/get_jac_term_6.m";
jac_term_6_func = matlabFunction(jac_term_6, "Vars", {umax_s, x_s, xd_s, xdd_s}, "File", fp_jac_term_6);

%%

fp_ddu_ddx = "sym_generated/get_ddu_ddx.m";
ddu_ddx_func = matlabFunction(ddu_ddx, "Vars", {x_s, xd_s}, "File", fp_ddu_ddx);

%%

fp_jac_term_1_dxd = "sym_generated/get_jac_term_1_dxd.m";
jac_term_1_dxd_func = matlabFunction(jac_term_1, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_1_dxd);

%%

fp_d_dxd_du_dt = "sym_generated/get_d_dxd_du_dt.m";
d_dxd_du_dt_func = matlabFunction(d_dxd_du_dt, "Vars", {x_s, xd_s}, "File", fp_d_dxd_du_dt);

%%

fp_jac_term_2_dxd = "sym_generated/get_jac_term_2_dxd.m";
jac_term_2_dxd_func = matlabFunction(jac_term_2, "Vars", {umax_s, x_s, xd_s, xdd_s}, "File", fp_jac_term_2_dxd);
%%

fp_jac_term_3_dxd = "sym_generated/get_jac_term_3_dxd.m";
jac_term_3_dxd_func = matlabFunction(jac_term_3, "Vars", {umax_s, x_s, xd_s, xdd_s}, "File", fp_jac_term_3_dxd);

%%

fp_jac_term_4_dxd = "sym_generated/get_jac_term_4_dxd.m";
jac_term_4_dxd_func = matlabFunction(jac_term_4, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_4_dxd);

%%

fp_jac_term_5_dxd = "sym_generated/get_jac_term_5_dxd.m";
jac_term_5_dxd_func = matlabFunction(jac_term_5, "Vars", {umax_s, x_s, xd_s, xdd_s}, "File", fp_jac_term_5_dxd);

%%

fp_jac_term_6_dxd = "sym_generated/get_jac_term_6_dxd.m";
jac_term_6_dxd_func = matlabFunction(jac_term_6, "Vars", {umax_s, x_s, xd_s, xdd_s}, "File", fp_jac_term_6_dxd);

%%

fp_jac_term_2_dxdd = "sym_generated/get_jac_term_2_dxdd.m";
jac_term_2_dxdd_func = matlabFunction(jac_term_2, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_2_dxdd);
%%
fp_jac_term_3_dxdd = "sym_generated/get_jac_term_3_dxdd.m";
jac_term_3_dxdd_func = matlabFunction(jac_term_3, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_3_dxdd);
%%
fp_jac_term_5_dxdd = "sym_generated/get_jac_term_5_dxdd.m";
jac_term_5_dxdd_func = matlabFunction(jac_term_5, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_5_dxdd);
%%
fp_jac_term_6_dxdd = "sym_generated/get_jac_term_6_dxdd.m";
jac_term_6_dxdd_func = matlabFunction(jac_term_6, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_6_dxdd);
%%
fp_d_dxdd = "sym_generated/get_d_dxdd.m";
d_dxdd_func = matlabFunction(d_dxdd_barrier_contribution_sym, "Vars", {k_cons, umax_s, x_s, xd_s}, "File", fp_d_dxdd);
%%
fp_d_dx = "sym_generated/get_d_dx.m";
d_dx_func = matlabFunction(d_dx_barrier_contribution_sym, "Vars", {k_cons, umax_s, x_s, xd_s, xdd_s}, "File", fp_d_dx);
%%
fp_d_dxd = "sym_generated/get_d_dxd.m";
d_dxd_func = matlabFunction(d_dxd_barrier_contribution_sym, "Vars", {k_cons, umax_s, x_s, xd_s, xdd_s}, "File", fp_d_dxd);
%%
fp_jac_term_7 = "sym_generated/get_jac_term_7.m";
jac_term_7_func = matlabFunction(jac_term_7, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_7);
%%
fp_jac_term_8 = "sym_generated/get_jac_term_8.m";
jac_term_8_func = matlabFunction(jac_term_8, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_8);
%%
fp_d_dxd_du_dx = "sym_generated/get_d_dxd_du_dx.m";
d_dxd_du_dx_func = matlabFunction(d_dxd_du_dx, "Vars", {x_s}, "File", fp_d_dxd_du_dx);
%%

fp_jac_term_7_dxd = "sym_generated/get_jac_term_7_dxd.m";
jac_term_7_dxd_func = matlabFunction(jac_term_7, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_7_dxd);
%%
fp_jac_term_8_dxd = "sym_generated/get_jac_term_8_dxd.m";
jac_term_8_dxd_func = matlabFunction(jac_term_8, "Vars", {umax_s, x_s, xd_s}, "File", fp_jac_term_8_dxd);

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

%%
dHdot_dx_res = zeros(NB, NB, 2*NB, num_tests);
ddH_ddq_res = zeros(NB,NB,NB,NB, num_tests);
d_dx_dt_dg_dxd_res = zeros(2*NB,2*NB,num_tests);
jac_term_1_res = zeros(2*NB,2*NB, num_tests);
dH_dx_res = zeros(NB,NB,2*NB,num_tests);
d_dx_dg_dxd_res = zeros(2*NB,2*NB,num_tests);
d_dx_du_dt_res = zeros(2*NB,NB,num_tests);
jac_term_2_res = zeros(2*NB,2*NB, num_tests);
jac_term_3_res = zeros(2*NB,2*NB, num_tests);
jac_term_4_res = zeros(2*NB,2*NB,num_tests);
jac_term_5_res = zeros(2*NB,2*NB,num_tests);
jac_term_6_res = zeros(2*NB,2*NB,num_tests);
ddu_ddx_res = zeros(2*NB,NB,2*NB,num_tests);
ddu_ddq_res = zeros(NB,NB,NB,num_tests);
du_dq_res = zeros(NB,NB,num_tests);
jac_term_1_dxd_res = zeros(2*NB,2*NB, num_tests);
d_dxd_du_dt_res = zeros(2*NB,NB,num_tests);
jac_term_2_dxd_res = zeros(2*NB,2*NB,num_tests);
jac_term_3_dxd_res = zeros(2*NB,2*NB, num_tests);
jac_term_4_dxd_res = zeros(2*NB,2*NB,num_tests);
jac_term_5_dxd_res = zeros(2*NB,2*NB,num_tests);
jac_term_6_dxd_res = zeros(2*NB,2*NB,num_tests);
jac_term_7_dxd_res = zeros(2*NB,2*NB,num_tests);
jac_term_8_dxd_res = zeros(2*NB,2*NB,num_tests);
jac_term_2_dxdd_res = zeros(2*NB,2*NB,num_tests);
jac_term_3_dxdd_res = zeros(2*NB,2*NB,num_tests);
jac_term_5_dxdd_res = zeros(2*NB,2*NB,num_tests);
jac_term_6_dxdd_res = zeros(2*NB,2*NB,num_tests);
d_dxdd_res = zeros(2*NB,2*NB,num_tests);
d_dx_res = zeros(2*NB,2*NB,num_tests);
d_dxd_res = zeros(2*NB,2*NB,num_tests);
jac_term_7_res = zeros(2*NB,2*NB,num_tests);
jac_term_8_res = zeros(2*NB,2*NB,num_tests);
d_dxd_du_dx_res = zeros(2*NB,NB,2*NB, num_tests);
d_dxd_dg_dx_res = zeros(2*NB,2*NB,num_tests);

for ii = 1:num_tests
%     dHdot_dx_res(:,:,:,ii) = dHdot_dx_func(test_X(:,ii), test_Xd(:,ii));
%     ddH_ddq_res(:,:,:,:,ii) = ddH_ddq_func(test_X(:,ii));
%     d_dx_dt_dg_dxd_res(:,:,ii) = d_dx_dt_dg_dxd_test_func(test_X(:,ii), test_Xd(:,ii));
%     jac_term_1_res(:,:,ii) = jac_term_1_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
%     dH_dx_res(:,:,:,ii) = dH_dx_func(test_X(:,ii));
%     d_dx_dg_dxd_res(:,:,ii) = d_dx_dg_dxd_test_func(test_X(:,ii));
%     d_dx_du_dt_res(:,:,ii) = d_dx_du_dt_func(test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
%     jac_term_2_res(:,:,ii) = jac_term_2_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
%     jac_term_3_res(:,:,ii) = jac_term_3_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
%     jac_term_4_res(:,:,ii) = jac_term_4_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
%     jac_term_5_res(:,:,ii) = jac_term_5_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
%     jac_term_6_res(:,:,ii) = jac_term_6_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
%       ddu_ddx_res(:,:,:,ii) = ddu_ddx_func(test_X(:,ii), test_Xd(:,ii));
%     ddu_ddq_res(:,:,:,ii) = ddu_ddq_func(test_X(:,ii), test_Xd(:,ii));
%     du_dq_res(:,:,ii) = du_dq_func(test_X(:,ii), test_Xd(:,ii));
%     jac_term_1_dxd_res(:,:,ii) = jac_term_1_dxd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
%     d_dxd_du_dt_res(:,:,ii) = d_dxd_du_dt_func(test_X(:,ii), test_Xd(:,ii));
%     jac_term_2_dxd_res(:,:,ii) = jac_term_2_dxd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
%     jac_term_3_dxd_res(:,:,ii) = jac_term_3_dxd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
%     jac_term_4_dxd_res(:,:,ii) = jac_term_4_dxd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
%     jac_term_5_dxd_res(:,:,ii) = jac_term_5_dxd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
%     jac_term_6_dxd_res(:,:,ii) = jac_term_6_dxd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
    jac_term_2_dxdd_res(:,:,ii) = jac_term_2_dxdd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
%     jac_term_3_dxdd_res(:,:,ii) = jac_term_3_dxdd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
%     jac_term_5_dxdd_res(:,:,ii) = jac_term_5_dxdd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
%     jac_term_6_dxdd_res(:,:,ii) = jac_term_6_dxdd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
%     d_dxdd_res(:,:,ii) = d_dxdd_func(test_k_cons, test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
      %d_dx_res(:,:,ii) = d_dx_func(test_k_cons, test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
%       d_dxd_res(:,:,ii) = d_dxd_func(test_k_cons, test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii));
      %ddu_ddq_res(:,:,:,ii) = ddu_ddq_func(test_X(:,ii), test_Xd(:,ii));
      %jac_term_7_res(:,:,ii) = jac_term_7_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
      %jac_term_8_res(:,:,ii) = jac_term_8_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
      %d_dxd_du_dx_res(:,:,:,ii) = d_dxd_du_dx_func(test_X(:,ii));
      %jac_term_7_dxd_res(:,:,ii) = jac_term_7_dxd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
%       jac_term_8_dxd_res(:,:,ii) = jac_term_8_dxd_func(test_Umax(:,ii), test_X(:,ii), test_Xd(:,ii));
      %d_dxd_dg_dx_res(:,:,ii) = d_dxd_dg_dx_test_func(test_X(:,ii));
end

%%

fp_data_dHdot_dx = "../tests/matlab_files/data_aghf_jacobian_dHdot_dx.mat";
save(fp_data_dHdot_dx, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "dHdot_dx_res");

fp_data_ddH_ddq = "../tests/matlab_files/data_aghf_jacobian_ddH_ddq.mat";
save(fp_data_ddH_ddq, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "ddH_ddq_res");

fp_data_d_dx_dt_dg_dxd = "../tests/matlab_files/data_aghf_jacobian_d_dx_dt_dg_dxd.mat";
save(fp_data_d_dx_dt_dg_dxd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dx_dt_dg_dxd_res");

fp_data_jac_term_1 = "../tests/matlab_files/data_aghf_jacobian_jac_term_1.mat";
save(fp_data_jac_term_1, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_1_res");

fp_data_dH_dx = "../tests/matlab_files/data_aghf_jacobian_dH_dx.mat";
save(fp_data_dH_dx, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "dH_dx_res");

fp_data_d_dx_dg_dxd = "../tests/matlab_files/data_aghf_jacobian_d_dx_dg_dxd.mat";
save(fp_data_d_dx_dg_dxd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dx_dg_dxd_res");

fp_data_d_dx_du_dt = "../tests/matlab_files/data_aghf_jacobian_d_dx_du_dt.mat";
save(fp_data_d_dx_du_dt, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dx_du_dt_res");

fp_data_jac_term_2 = "../tests/matlab_files/data_aghf_jacobian_jac_term_2.mat";
save(fp_data_jac_term_2, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_2_res");

fp_data_jac_term_3 = "../tests/matlab_files/data_aghf_jacobian_jac_term_3.mat";
save(fp_data_jac_term_3, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_3_res");

fp_data_jac_term_4 = "../tests/matlab_files/data_aghf_jacobian_jac_term_4.mat";
save(fp_data_jac_term_4, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_4_res");

fp_data_jac_term_5 = "../tests/matlab_files/data_aghf_jacobian_jac_term_5.mat";
save(fp_data_jac_term_5, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_5_res");

fp_data_jac_term_6 = "../tests/matlab_files/data_aghf_jacobian_jac_term_6.mat";
save(fp_data_jac_term_6, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_6_res");
%%
fp_data_ddu_ddx = "../tests/matlab_files/data_aghf_jacobian_ddu_ddx.mat";
save(fp_data_ddu_ddx, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "ddu_ddx_res");
%%
fp_data_ddu_ddq = "../tests/matlab_files/data_aghf_jacobian_ddu_ddq.mat";
save(fp_data_ddu_ddq, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "ddu_ddq_res");
%%
fp_data_du_dq = "../tests/matlab_files/data_aghf_jacobian_du_dq.mat";
save(fp_data_du_dq, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "du_dq_res");

fp_data_jac_term_1_dxd = "../tests/matlab_files/data_aghf_jacobian_jac_term_1_dxd.mat";
save(fp_data_jac_term_1_dxd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_1_dxd_res");

fp_data_d_dxd_du_dt = "../tests/matlab_files/data_aghf_jacobian_d_dxd_du_dt.mat";
save(fp_data_d_dxd_du_dt, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dxd_du_dt_res");
%%
fp_data_jac_term_2_dxd = "../tests/matlab_files/data_aghf_jacobian_jac_term_2_dxd.mat";
save(fp_data_jac_term_2_dxd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_2_dxd_res");
%%
fp_data_jac_term_3_dxd = "../tests/matlab_files/data_aghf_jacobian_jac_term_3_dxd.mat";
save(fp_data_jac_term_3_dxd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_3_dxd_res");

%%

fp_data_jac_term_4_dxd = "../tests/matlab_files/data_aghf_jacobian_jac_term_4_dxd.mat";
save(fp_data_jac_term_4_dxd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_4_dxd_res");

%%
fp_data_jac_term_5_dxd = "../tests/matlab_files/data_aghf_jacobian_jac_term_5_dxd.mat";
save(fp_data_jac_term_5_dxd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_5_dxd_res");

%%
fp_data_jac_term_6_dxd = "../tests/matlab_files/data_aghf_jacobian_jac_term_6_dxd.mat";
save(fp_data_jac_term_6_dxd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_6_dxd_res");
%%
fp_data_jac_term_2_dxdd = "../tests/matlab_files/data_aghf_jacobian_jac_term_2_dxdd.mat";
save(fp_data_jac_term_2_dxdd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_2_dxdd_res");
%%
fp_data_jac_term_3_dxdd = "../tests/matlab_files/data_aghf_jacobian_jac_term_3_dxdd.mat";
save(fp_data_jac_term_3_dxdd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_3_dxdd_res");
%%
fp_data_jac_term_5_dxdd = "../tests/matlab_files/data_aghf_jacobian_jac_term_5_dxdd.mat";
save(fp_data_jac_term_5_dxdd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_5_dxdd_res");
%%
fp_data_jac_term_6_dxdd = "../tests/matlab_files/data_aghf_jacobian_jac_term_6_dxdd.mat";
save(fp_data_jac_term_6_dxdd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_6_dxdd_res");
%%
fp_data_d_dxdd = "../tests/matlab_files/data_aghf_jacobian_d_dxdd.mat";
save(fp_data_d_dxdd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dxdd_res");
%%
fp_data_d_dx = "../tests/matlab_files/data_aghf_jacobian_d_dx.mat";
save(fp_data_d_dx, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dx_res");
%%
fp_data_d_dxd = "../tests/matlab_files/data_aghf_jacobian_d_dxd.mat";
save(fp_data_d_dxd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dxd_res");
%%
fp_data_jac_term_7 = "../tests/matlab_files/data_aghf_jacobian_jac_term_7.mat";
save(fp_data_jac_term_7, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_7_res");
%%
fp_data_jac_term_8 = "../tests/matlab_files/data_aghf_jacobian_jac_term_8.mat";
save(fp_data_jac_term_8, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_8_res");
%%
fp_data_d_dxd_du_dx = "../tests/matlab_files/data_aghf_jacobian_d_dxd_du_dx.mat";
save(fp_data_d_dxd_du_dx, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dxd_du_dx_res");
%%
fp_data_jac_term_7_dxd = "../tests/matlab_files/data_aghf_jacobian_jac_term_7_dxd.mat";
save(fp_data_jac_term_7_dxd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_7_dxd_res");
%%
fp_data_d_dxd_dg_dx = "../tests/matlab_files/data_aghf_jacobian_d_dxd_dg_dx.mat";
save(fp_data_d_dxd_dg_dx, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "d_dxd_dg_dx_res");
%%
fp_data_jac_term_8_dxd = "../tests/matlab_files/data_aghf_jacobian_jac_term_8_dxd.mat";
save(fp_data_jac_term_8_dxd, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "jac_term_8_dxd_res");
%% Building analytical jacobian (dx)

dS_dg = diff(step_fun_s, tt_diff_s);
syms ddS_ddg
ddS_ddg = (-1) * k_step.^2 * (tanh(k_step * tt_diff_s) - tanh(k_step * tt_diff_s)^3);

jac_term_1 = sym(zeros(2*NB,2*NB));
jac_term_2 = sym(zeros(2*NB,2*NB));
jac_term_3 = sym(zeros(2*NB,2*NB));
jac_term_4 = sym(zeros(2*NB,2*NB));
jac_term_5 = sym(zeros(2*NB,2*NB));
jac_term_6 = sym(zeros(2*NB,2*NB));
jac_term_7 = sym(zeros(2*NB,2*NB));
jac_term_8 = sym(zeros(2*NB,2*NB));


for ii = 1:length(cons_idx)
    
    g_u_low = -umax_s(cons_idx(ii)) - u_s(cons_idx(ii));
    dg_dx_low = (-1) * du_dx(:,cons_idx(ii));
    dg_dxd_low = (-1) * du_dxd(:,cons_idx(ii));
    d_dt_dg_dxd_low = (-1) * d_dt_du_dxd(:,cons_idx(ii));
    d_dx_dg_dxd_low = sym(zeros(2*NB,2*NB));
    d_dx_dg_dxd_low(NB+1:2*NB,:) = (-1) * squeeze(dH_dx(:,cons_idx(ii),:));
    d_dx_dt_dg_dxd_low = sym(zeros(2*NB,2*NB));
    d_dx_dt_dg_dxd_low(NB+1:2*NB,:) = (-1) * squeeze(dHdot_dx(:,cons_idx(ii),:));
    dS_dx_low = du_dx(:,cons_idx(ii)) * (-1) * subs(dS_dg, tt_diff_s, g_u_low);
    dg_dt_low = (-1) * du_dt(cons_idx(ii));
    dS_dt_low = dg_dt_low * subs(dS_dg, tt_diff_s, g_u_low);
    d_dx_dS_dg_low = dg_dx_low * subs(ddS_ddg, tt_diff_s, g_u_low);
    d_dx_dS_dt_low = (-1) * d_dx_du_dt(:,cons_idx(ii)) * subs(dS_dg, tt_diff_s, g_u_low) + d_dx_dS_dg_low * dg_dt_low;
    d_dt_dS_dg_low = (-1) * (k_step.^2) * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low) * (-1) * du_dt(cons_idx(ii));
    d_dx_dt_dS_dg_low = 2 * k_step.^3 * dg_dx_low * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low)^2 * (-1) * du_dt(cons_idx(ii)) + ...
                        (-1) * k_step.^3 * dg_dx_low * sech(k_step * g_u_low)^4 * (-1) * du_dt(cons_idx(ii)) + ...
                        (-1) * k_step.^2 * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low) * (-1) * d_dx_du_dt(:,cons_idx(ii));
    d_dx_dg_dx_low = (-1) * squeeze(ddu_ddx(:,cons_idx(ii),:));
    
    g_u_high = u_s(cons_idx(cons_idx(ii))) - umax_s(cons_idx(cons_idx(ii)));
    dg_dx_high = (1) * du_dx(:,cons_idx(ii));
    dg_dxd_high = (1) * du_dxd(:,cons_idx(ii));
    d_dt_dg_dxd_high = (1) * d_dt_du_dxd(:,cons_idx(ii));
    d_dx_dg_dxd_high = sym(zeros(2*NB,2*NB));
    d_dx_dg_dxd_high(NB+1:2*NB,:) = (1) * squeeze(dH_dx(:,cons_idx(ii),:));
    d_dx_dt_dg_dxd_high = sym(zeros(2*NB,2*NB));
    d_dx_dt_dg_dxd_high(NB+1:2*NB,:) = (1) * squeeze(dHdot_dx(:,cons_idx(ii),:));
    dS_dx_high = du_dx(:,cons_idx(ii)) * (1) * subs(dS_dg, tt_diff_s, g_u_high);
    dg_dt_high = (1) * du_dt(cons_idx(ii));
    dS_dt_high = dg_dt_high * subs(dS_dg, tt_diff_s, g_u_high);
    d_dx_dS_dg_high = dg_dx_high * subs(ddS_ddg, tt_diff_s, g_u_high);
    d_dx_dS_dt_high = (1) * d_dx_du_dt(:,cons_idx(ii)) * subs(dS_dg, tt_diff_s, g_u_high) + d_dx_dS_dg_high * dg_dt_high;
    d_dt_dS_dg_high = (-1) * (k_step.^2) * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high) * (1) * du_dt(cons_idx(ii));
    d_dx_dt_dS_dg_high = 2 * k_step.^3 * dg_dx_high * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high)^2 * (1) * du_dt(cons_idx(ii)) + ...
                         (-1) * k_step.^3 * dg_dx_high * sech(k_step * g_u_high)^4 * (1) * du_dt(cons_idx(ii)) + ...
                         (-1) * k_step.^2 * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high) * (1) * d_dx_du_dt(:,cons_idx(ii));
    d_dx_dg_dx_high = (1) * squeeze(ddu_ddx(:,cons_idx(ii),:));
                     
    
    jac_term_1 = jac_term_1 + d_dx_dt_dg_dxd_low * 2 * g_u_low * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              d_dt_dg_dxd_low * 2 * dg_dx_low' * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              d_dt_dg_dxd_low * 2 * g_u_low * dS_dx_low';
                          
    jac_term_1 = jac_term_1 + d_dx_dt_dg_dxd_high * 2 * g_u_high * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              d_dt_dg_dxd_high * 2 * dg_dx_high' * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              d_dt_dg_dxd_high * 2 * g_u_high * dS_dx_high';
                          
    jac_term_2 = jac_term_2 + d_dx_dg_dxd_low * 2 * dg_dt_low * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              dg_dxd_low * 2 * (-1) * d_dx_du_dt(:,cons_idx(ii))' * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              dg_dxd_low * 2 * dg_dt_low * dS_dx_low';
                          
    jac_term_2 = jac_term_2 + d_dx_dg_dxd_high * 2 * dg_dt_high * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              dg_dxd_high * 2 * (1) * d_dx_du_dt(:,cons_idx(ii))' * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              dg_dxd_high * 2 * dg_dt_high * dS_dx_high';
                          
    jac_term_3 = jac_term_3 + d_dx_dg_dxd_low * 2 * g_u_low * dS_dt_low + ...
                              dg_dxd_low * 2 * dg_dx_low' * dS_dt_low + ...
                              dg_dxd_low * 2 * g_u_low * d_dx_dS_dt_low';
                          
    jac_term_3 = jac_term_3 + d_dx_dg_dxd_high * 2 * g_u_high * dS_dt_high + ...
                              dg_dxd_high * 2 * dg_dx_high' * dS_dt_high + ...
                              dg_dxd_high * 2 * g_u_high * d_dx_dS_dt_high';
                          
    jac_term_4 = jac_term_4 + d_dx_dt_dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * g_u_low.^2 + ...
                              d_dt_dg_dxd_low * d_dx_dS_dg_low' * g_u_low.^2 + ...
                              d_dt_dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * dg_dx_low' * 2 * g_u_low;
                          
    jac_term_4 = jac_term_4 + d_dx_dt_dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * g_u_high.^2 + ...
                              d_dt_dg_dxd_high * d_dx_dS_dg_high' * g_u_high.^2 + ...
                              d_dt_dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * dg_dx_high' * 2 * g_u_high;
                          
    jac_term_5 = jac_term_5 + d_dx_dg_dxd_low * d_dt_dS_dg_low * g_u_low.^2 + ...
                              dg_dxd_low * d_dx_dt_dS_dg_low' * g_u_low.^2 + ...
                              dg_dxd_low * d_dt_dS_dg_low * dg_dx_low' * 2 * g_u_low;
                          
    jac_term_5 = jac_term_5 + d_dx_dg_dxd_high * d_dt_dS_dg_high * g_u_high.^2 + ...
                              dg_dxd_high * d_dx_dt_dS_dg_high' * g_u_high.^2 + ...
                              dg_dxd_high * d_dt_dS_dg_high * dg_dx_high' * 2 * g_u_high;
                          
    jac_term_6 = jac_term_6 + d_dx_dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * 2 * g_u_low * dg_dt_low + ...
                              dg_dxd_low * d_dx_dS_dg_low' * 2 * g_u_low * dg_dt_low + ...
                              dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * 2 * dg_dx_low' * dg_dt_low + ...
                              dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * 2 * g_u_low * (-1) * d_dx_du_dt(:,cons_idx(ii))';
      
    jac_term_6 = jac_term_6 + d_dx_dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * g_u_high * dg_dt_high + ...
                              dg_dxd_high * d_dx_dS_dg_high' * 2 * g_u_high * dg_dt_high + ...
                              dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * dg_dx_high' * dg_dt_high + ...
                              dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * g_u_high * (1) * d_dx_du_dt(:,cons_idx(ii))';
      
    jac_term_7 = jac_term_7 + d_dx_dg_dx_low * 2 * g_u_low * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              dg_dx_low * 2 * dg_dx_low' * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              dg_dx_low * 2 * g_u_low * dS_dx_low';
                          
    jac_term_7 = jac_term_7 + d_dx_dg_dx_high * 2 * g_u_high * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              dg_dx_high * 2 * dg_dx_high' * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              dg_dx_high * 2 * g_u_high * dS_dx_high';
                          
    jac_term_8 = jac_term_8 + d_dx_dg_dx_low * subs(dS_dg, tt_diff_s, g_u_low) * g_u_low.^2 + ...
                              dg_dx_low * d_dx_dS_dg_low' * g_u_low.^2 + ...
                              dg_dx_low * subs(dS_dg, tt_diff_s, g_u_low) * dg_dx_low' * 2 * g_u_low;
                          
    jac_term_8 = jac_term_8 + d_dx_dg_dx_high * subs(dS_dg, tt_diff_s, g_u_high) * g_u_high.^2 + ...
                              dg_dx_high * d_dx_dS_dg_high' * g_u_high.^2 + ...
                              dg_dx_high * subs(dS_dg, tt_diff_s, g_u_high) * dg_dx_high' * 2 * g_u_high;
                          
             
    
end

%% Verify terms (dx)

db_dxd_sym = jacobian(b, xd_s).';
db_dxd_sym_f = subs(db_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
d_dt_db_dxd_sym_f = diff(db_dxd_sym_f, t);
d_dt_db_dxd_sym = subs(d_dt_db_dxd_sym_f, diff_vars, new_vars);
d_dx_dt_db_dxd_sym = jacobian(d_dt_db_dxd_sym, x_s);

d_dx_dt_db_dxd_ana = k_cons * (jac_term_1 + jac_term_2 + jac_term_3 + jac_term_4 + jac_term_5 + jac_term_6);

%simplify(d_dx_dt_db_dxd_sym - d_dx_dt_db_dxd_ana)

db_dx_sym = jacobian(b, x_s).';
d_dx_db_dx_sym = jacobian(db_dx_sym, x_s);

d_dx_db_dx_ana = k_cons * (jac_term_7 + jac_term_8);

%simplify(d_dx_db_dx_sym - d_dx_db_dx_ana)


barrier_contribution = d_dt_db_dxd_sym - db_dx_sym;
d_dx_barrier_contribution_sym = jacobian(barrier_contribution, x_s);

d_dx_barrier_contribution_ana = d_dx_dt_db_dxd_ana - d_dx_db_dx_ana;

%simplify(d_dx_barrier_contribution_sym - d_dx_barrier_contribution_ana)


%% Building analytical jacobian (dxd)

dS_dg = diff(step_fun_s, tt_diff_s);
syms ddS_ddg
ddS_ddg = (-1) * k_step.^2 * (tanh(k_step * tt_diff_s) - tanh(k_step * tt_diff_s)^3);

jac_term_1 = sym(zeros(2*NB,2*NB));
jac_term_2 = sym(zeros(2*NB,2*NB));
jac_term_3 = sym(zeros(2*NB,2*NB));
jac_term_4 = sym(zeros(2*NB,2*NB));
jac_term_5 = sym(zeros(2*NB,2*NB));
jac_term_6 = sym(zeros(2*NB,2*NB));
jac_term_7 = sym(zeros(2*NB,2*NB));
jac_term_8 = sym(zeros(2*NB,2*NB));

for ii = 1:length(cons_idx)
    
    g_u_low = -umax_s(cons_idx(ii)) - u_s(cons_idx(ii));
    d_dxd_dt_dg_dxd_low = sym(zeros(2*NB,2*NB));
    d_dxd_dt_dg_dxd_low(1+NB:2*NB,:) = (-1) * squeeze(dHdot_dxd(:,cons_idx(ii),:));
    d_dxd_dg_dx_low = (-1) * squeeze(d_dxd_du_dx(:,cons_idx(ii),:));
    dg_dx_low = (-1) * du_dx(:,cons_idx(ii));
    dg_dxd_low = (-1) * du_dxd(:,cons_idx(ii));
    d_dt_dg_dxd_low = (-1) * d_dt_du_dxd(:,cons_idx(ii));
    dS_dxd_low = subs(dS_dg, tt_diff_s, g_u_low) * (-1) * du_dxd(:,cons_idx(ii));
    dg_dt_low = (-1) * du_dt(cons_idx(ii));
    d_dxd_dg_dt_low = (-1) * d_dxd_du_dt(:,cons_idx(ii));
    dS_dt_low = subs(dS_dg, tt_diff_s, g_u_low) * (-1) * du_dt(cons_idx(ii));
    d_dxd_dS_dg_low = subs(ddS_ddg, tt_diff_s, g_u_low) * dg_dxd_low;
    d_dt_dS_dg_low = (-1) * (k_step.^2) * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low) * (-1) * du_dt(cons_idx(ii));
    d_dxd_dS_dt_low = d_dxd_dS_dg_low * (-1) * du_dt(cons_idx(ii)) + d_dxd_du_dt(:,cons_idx(ii)) * (-1) * subs(dS_dg, tt_diff_s, g_u_low);
    d_dxd_dt_dS_dg_low = 2 * k_step.^3 * dg_dxd_low * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low)^2 * (-1) * du_dt(cons_idx(ii)) + ...
                        (-1) * k_step.^3 * dg_dxd_low * sech(k_step * g_u_low)^4 * (-1) * du_dt(cons_idx(ii)) + ...
                        (-1) * k_step.^2 * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low) * (-1) * d_dxd_du_dt(:,cons_idx(ii));
    
    
    
    g_u_high = u_s(cons_idx(ii)) - umax_s(cons_idx(ii));
    d_dxd_dt_dg_dxd_high = sym(zeros(2*NB,2*NB));
    d_dxd_dt_dg_dxd_high(1+NB:2*NB,:) = (1) * squeeze(dHdot_dxd(:,cons_idx(ii),:));
    d_dxd_dg_dx_high = (1) * squeeze(d_dxd_du_dx(:,cons_idx(ii),:));
    dg_dx_high = (1) * du_dx(:,cons_idx(ii));
    dg_dxd_high = (1) * du_dxd(:,cons_idx(ii));
    d_dt_dg_dxd_high = (1) * d_dt_du_dxd(:,cons_idx(ii));
    dS_dxd_high = subs(dS_dg, tt_diff_s, g_u_high) * (1) * du_dxd(:,cons_idx(ii));
    dg_dt_high = (1) * du_dt(cons_idx(ii));
    d_dxd_dg_dt_high = (1) * d_dxd_du_dt(:,cons_idx(ii));
    dS_dt_high = subs(dS_dg, tt_diff_s, g_u_high) * (1) * du_dt(cons_idx(ii));
    d_dxd_dS_dg_high = subs(ddS_ddg, tt_diff_s, g_u_high) * dg_dxd_high;
    d_dt_dS_dg_high = (-1) * (k_step.^2) * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high) * (1) * du_dt(cons_idx(ii));
    d_dxd_dS_dt_high = d_dxd_dS_dg_high * (1) * du_dt(cons_idx(ii)) + d_dxd_du_dt(:,cons_idx(ii)) * (1) * subs(dS_dg, tt_diff_s, g_u_high);
    d_dxd_dt_dS_dg_high = 2 * k_step.^3 * dg_dxd_high * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high)^2 * (1) * du_dt(cons_idx(ii)) + ...
                         (-1) * k_step.^3 * dg_dxd_high * sech(k_step * g_u_high)^4 * (1) * du_dt(cons_idx(ii)) + ...
                         (-1) * k_step.^2 * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high) * (1) * d_dxd_du_dt(:,cons_idx(ii));
    
    
    jac_term_1 = jac_term_1 + d_dxd_dt_dg_dxd_high * 2 * g_u_high * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              d_dt_dg_dxd_high * 2 * dg_dxd_high' * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              d_dt_dg_dxd_high * 2 * g_u_high * dS_dxd_high';
                          
    jac_term_1 = jac_term_1 + d_dxd_dt_dg_dxd_low * 2 * g_u_low * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              d_dt_dg_dxd_low * 2 * dg_dxd_low' * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              d_dt_dg_dxd_low * 2 * g_u_low * dS_dxd_low';
                          
    jac_term_2 = jac_term_2 + dg_dxd_high * 2 * d_dxd_dg_dt_high' * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              dg_dxd_high * 2 * dg_dt_high * dS_dxd_high';
                          
    jac_term_2 = jac_term_2 + dg_dxd_low * 2 * d_dxd_dg_dt_low' * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              dg_dxd_low * 2 * dg_dt_low * dS_dxd_low';
                          
                          
    jac_term_3 = jac_term_3 + dg_dxd_high * 2 * dg_dxd_high' * dS_dt_high + ...
                              dg_dxd_high * 2 * g_u_high * d_dxd_dS_dt_high';
                          
    jac_term_3 = jac_term_3 + dg_dxd_low * 2 * dg_dxd_low' * dS_dt_low + ...
                              dg_dxd_low * 2 * g_u_low * d_dxd_dS_dt_low';
                          
    jac_term_4 = jac_term_4 + d_dxd_dt_dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * g_u_high.^2 + ...
                              d_dt_dg_dxd_high * d_dxd_dS_dg_high' * g_u_high.^2 + ...
                              d_dt_dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * g_u_high * dg_dxd_high';
                          
    jac_term_4 = jac_term_4 + d_dxd_dt_dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * g_u_low.^2 + ...
                              d_dt_dg_dxd_low * d_dxd_dS_dg_low' * g_u_low.^2 + ...
                              d_dt_dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * 2 * g_u_low * dg_dxd_low';
                          
    jac_term_5 = jac_term_5 + dg_dxd_high * d_dxd_dt_dS_dg_high' * g_u_high.^2 + ...
                              dg_dxd_high * d_dt_dS_dg_high * 2 * g_u_high * dg_dxd_high';
                          
    jac_term_5 = jac_term_5 + dg_dxd_low * d_dxd_dt_dS_dg_low' * g_u_low.^2 + ...
                              dg_dxd_low * d_dt_dS_dg_low * 2 * g_u_low * dg_dxd_low';
                          
    jac_term_6 = jac_term_6 + dg_dxd_high * d_dxd_dS_dg_high' * 2 * g_u_high * dg_dt_high + ...
                              dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * dg_dxd_high' * dg_dt_high + ...
                              dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * g_u_high * (1) * d_dxd_du_dt(:,cons_idx(ii))';
                          
    jac_term_6 = jac_term_6 + dg_dxd_low * d_dxd_dS_dg_low' * 2 * g_u_low * dg_dt_low + ...
                              dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * 2 * dg_dxd_low' * dg_dt_low + ...
                              dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * 2 * g_u_low * (-1) * d_dxd_du_dt(:,cons_idx(ii))';
                          
    jac_term_7 = jac_term_7 + d_dxd_dg_dx_high * 2 * g_u_high * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              dg_dx_high * 2 * dg_dxd_high' * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              dg_dx_high * 2 * g_u_high * dS_dxd_high';
                          
    jac_term_7 = jac_term_7 + d_dxd_dg_dx_low * 2 * g_u_low * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              dg_dx_low * 2 * dg_dxd_low' * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              dg_dx_low * 2 * g_u_low * dS_dxd_low';

%     jac_term_7 = jac_term_7 + d_dxd_dg_dx_high * 2 * g_u_high * subs(step_fun_s, tt_diff_s, g_u_high) + ...
%                         dg_dx_high * 2 * dg_dxd_high' * subs(step_fun_s, tt_diff_s, g_u_high);
%                           
%     jac_term_7 = jac_term_7 + d_dxd_dg_dx_low * 2 * g_u_low * subs(step_fun_s, tt_diff_s, g_u_low) + ...
%                         dg_dx_low * 2 * dg_dxd_low' * subs(step_fun_s, tt_diff_s, g_u_low);
                          
    jac_term_8 = jac_term_8 + d_dxd_dg_dx_high * subs(dS_dg, tt_diff_s, g_u_high) * g_u_high.^2 + ...
                              dg_dx_high * d_dxd_dS_dg_high' * g_u_high.^2 + ...
                              dg_dx_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * g_u_high * dg_dxd_high';
                          
    jac_term_8 = jac_term_8 + d_dxd_dg_dx_low * subs(dS_dg, tt_diff_s, g_u_low) * g_u_low.^2 + ...
                              dg_dx_low * d_dxd_dS_dg_low' * g_u_low.^2 + ...
                              dg_dx_low * subs(dS_dg, tt_diff_s, g_u_low) * 2 * g_u_low * dg_dxd_low';
                          
  
end

%% Verify terms (dxd)

db_dxd_sym = jacobian(b, xd_s).';
db_dxd_sym_f = subs(db_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
d_dt_db_dxd_sym_f = diff(db_dxd_sym_f, t);
d_dt_db_dxd_sym = subs(d_dt_db_dxd_sym_f, diff_vars, new_vars);
d_dxd_dt_db_dxd_sym = jacobian(d_dt_db_dxd_sym, xd_s);

d_dxd_dt_db_dxd_ana = k_cons * (jac_term_1 + jac_term_2 + jac_term_3 + jac_term_4 + jac_term_5 + jac_term_6);

%simplify(d_dxd_dt_db_dxd_sym - d_dxd_dt_db_dxd_ana)

db_dx_sym = jacobian(b, x_s).';
d_dxd_db_dx_sym = jacobian(db_dx_sym, xd_s);

d_dxd_db_dx_ana = k_cons * (jac_term_7 + jac_term_8);

%simplify(d_dxd_db_dx_sym - d_dxd_db_dx_ana)


barrier_contribution = d_dt_db_dxd_sym - db_dx_sym;
d_dxd_barrier_contribution_sym = jacobian(barrier_contribution, xd_s);

d_dxd_barrier_contribution_ana = d_dxd_dt_db_dxd_ana - d_dxd_db_dx_ana;

%simplify(d_dxd_barrier_contribution_sym - d_dxd_barrier_contribution_ana)



%% Building analytical jacobian (dxdd)

dS_dg = diff(step_fun_s, tt_diff_s);
syms ddS_ddg
ddS_ddg = (-1) * k_step.^2 * (tanh(k_step * tt_diff_s) - tanh(k_step * tt_diff_s)^3);

jac_term_1 = sym(zeros(2*NB,2*NB));
jac_term_2 = sym(zeros(2*NB,2*NB));
jac_term_3 = sym(zeros(2*NB,2*NB));
jac_term_4 = sym(zeros(2*NB,2*NB));
jac_term_5 = sym(zeros(2*NB,2*NB));
jac_term_6 = sym(zeros(2*NB,2*NB));
jac_term_7 = sym(zeros(2*NB,2*NB));
jac_term_8 = sym(zeros(2*NB,2*NB));

cons_idx = [1, 2];


for ii = 1:length(cons_idx)
    
    g_u_low = -umax_s(cons_idx(ii)) - u_s(cons_idx(ii));
    dg_dxd_low = (-1) * du_dxd(:,cons_idx(ii));
    d_dxdd_dg_dt_low = (-1) * d_dxdd_du_dt(:,cons_idx(ii));
    d_dxdd_dt_dS_dg_low = (-1) * (k_step.^2) * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low) * (-1) * d_dxdd_du_dt(:,cons_idx(ii));
    
    g_u_high = u_s(cons_idx(ii)) - umax_s(cons_idx(ii));
    dg_dxd_high = (1) * du_dxd(:,cons_idx(ii));
    d_dxdd_dg_dt_high = (1) * d_dxdd_du_dt(:,cons_idx(ii));
    d_dxdd_dt_dS_dg_high = (-1) * (k_step.^2) * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high) * (1) * d_dxdd_du_dt(:,cons_idx(ii));
    
    jac_term_2 = jac_term_2 + dg_dxd_low * 2 * d_dxdd_dg_dt_low' * subs(step_fun_s, tt_diff_s, g_u_low);
    
    jac_term_2 = jac_term_2 + dg_dxd_high * 2 * d_dxdd_dg_dt_high' * subs(step_fun_s, tt_diff_s, g_u_high);

    temp_numerical_part = subs(step_fun_s, tt_diff_s, g_u_low);
    scalar_part = subs(temp_numerical_part, [umax_s; x_s; xd_s], [test_Umax(:,467); test_X(:,467); test_Xd(:,467)]);
    mat_part = subs(dg_dxd_low * 2 * d_dxdd_dg_dt_low', [umax_s; x_s; xd_s], [test_Umax(:,467); test_X(:,467); test_Xd(:,467)]);
    disp(double(scalar_part));
    disp(double(mat_part));
    disp(double(scalar_part * mat_part));
    
%     temp_numerical_part = (-1) * (k_step.^2) * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high);
%     disp(double(subs(temp_numerical_part, [umax_s; x_s; xd_s], [test_Umax(:,28); test_X(:,28); test_Xd(:,28)])));
%     disp(double(subs(d_dxdd_dg_dt_low, x_s, test_X(:,28))));

    jac_term_3 = jac_term_3 + dg_dxd_low * 2 * g_u_low * d_dxdd_dg_dt_low' * subs(dS_dg, tt_diff_s, g_u_low);
   
    jac_term_3 = jac_term_3 + dg_dxd_high * 2 * g_u_high * d_dxdd_dg_dt_high' * subs(dS_dg, tt_diff_s, g_u_high);
    
    jac_term_5 = jac_term_5 + dg_dxd_low * d_dxdd_dt_dS_dg_low' * g_u_low.^2;
    
    jac_term_5 = jac_term_5 + dg_dxd_high * d_dxdd_dt_dS_dg_high' * g_u_high.^2;
    
    jac_term_6 = jac_term_6 + dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * 2 * g_u_low * (-1) * d_dxdd_du_dt(:,cons_idx(ii))';
    
    jac_term_6 = jac_term_6 + dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * g_u_high * (1) * d_dxdd_du_dt(:,cons_idx(ii))';
    
    
end

% disp(double(subs(jac_term_5, [umax_s; x_s; xd_s], [test_Umax(:,28); test_X(:,28); test_Xd(:,28)])));

%% Verify terms (dxdd)

db_dxd_sym = jacobian(b, xd_s).';
db_dxd_sym_f = subs(db_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
d_dt_db_dxd_sym_f = diff(db_dxd_sym_f, t);
d_dt_db_dxd_sym = subs(d_dt_db_dxd_sym_f, diff_vars, new_vars);
d_dxdd_dt_db_dxd_sym = jacobian(d_dt_db_dxd_sym, xdd_s);

d_dxdd_dt_db_dxd_ana = k_cons * (jac_term_1 + jac_term_2 + jac_term_3 + jac_term_4 + jac_term_5 + jac_term_6);

%simplify(d_dxdd_dt_db_dxd_sym - d_dxdd_dt_db_dxd_ana)

db_dx_sym = jacobian(b, x_s).';
d_dxdd_db_dx_sym = jacobian(db_dx_sym, xdd_s);

d_dxdd_db_dx_ana = k_cons * (jac_term_7 + jac_term_8);

%simplify(d_dxdd_db_dx_sym - d_dxdd_db_dx_ana)


barrier_contribution = d_dt_db_dxd_sym - db_dx_sym;
d_dxdd_barrier_contribution_sym = jacobian(barrier_contribution, xdd_s);

d_dxdd_barrier_contribution_ana = d_dxdd_dt_db_dxd_ana - d_dxdd_db_dx_ana;

%simplify(d_dxdd_barrier_contribution_sym - d_dxdd_barrier_contribution_ana)

