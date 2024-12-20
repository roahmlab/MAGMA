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

%% computing C, H derivatives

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
    
    g_u_low = -umax_s(ii) - u_s(ii);
    dg_dx_low = (-1) * du_dx(:,ii);
    dg_dxd_low = (-1) * du_dxd(:,ii);
    d_dt_dg_dxd_low = (-1) * d_dt_du_dxd(:,ii);
    d_dx_dg_dxd_low = sym(zeros(2*NB,2*NB));
    d_dx_dg_dxd_low(NB+1:2*NB,:) = (-1) * squeeze(dH_dx(:,ii,:));
    d_dx_dt_dg_dxd_low = sym(zeros(2*NB,2*NB));
    d_dx_dt_dg_dxd_low(NB+1:2*NB,:) = (-1) * squeeze(dHdot_dx(:,ii,:));
    dS_dx_low = du_dx(:,ii) * (-1) * subs(dS_dg, tt_diff_s, g_u_low);
    dg_dt_low = (-1) * du_dt(ii);
    dS_dt_low = dg_dt_low * subs(dS_dg, tt_diff_s, g_u_low);
    d_dx_dS_dg_low = dg_dx_low * subs(ddS_ddg, tt_diff_s, g_u_low);
    d_dx_dS_dt_low = (-1) * d_dx_du_dt(:,ii) * subs(dS_dg, tt_diff_s, g_u_low) + d_dx_dS_dg_low * dg_dt_low;
    d_dt_dS_dg_low = (-1) * (k_step.^2) * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low) * (-1) * du_dt(ii);
    d_dx_dt_dS_dg_low = 2 * k_step.^3 * dg_dx_low * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low)^2 * (-1) * du_dt(ii) + ...
                        (-1) * k_step.^3 * dg_dx_low * sech(k_step * g_u_low)^4 * (-1) * du_dt(ii) + ...
                        (-1) * k_step.^2 * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low) * (-1) * d_dx_du_dt(:,ii);
    d_dx_dg_dx_low = (-1) * squeeze(ddu_ddx(:,ii,:));
    
    g_u_high = u_s(ii) - umax_s(ii);
    dg_dx_high = (1) * du_dx(:,ii);
    dg_dxd_high = (1) * du_dxd(:,ii);
    d_dt_dg_dxd_high = (1) * d_dt_du_dxd(:,ii);
    d_dx_dg_dxd_high = sym(zeros(2*NB,2*NB));
    d_dx_dg_dxd_high(NB+1:2*NB,:) = (1) * squeeze(dH_dx(:,ii,:));
    d_dx_dt_dg_dxd_high = sym(zeros(2*NB,2*NB));
    d_dx_dt_dg_dxd_high(NB+1:2*NB,:) = (1) * squeeze(dHdot_dx(:,ii,:));
    dS_dx_high = du_dx(:,ii) * (1) * subs(dS_dg, tt_diff_s, g_u_high);
    dg_dt_high = (1) * du_dt(ii);
    dS_dt_high = dg_dt_high * subs(dS_dg, tt_diff_s, g_u_high);
    d_dx_dS_dg_high = dg_dx_high * subs(ddS_ddg, tt_diff_s, g_u_high);
    d_dx_dS_dt_high = (1) * d_dx_du_dt(:,ii) * subs(dS_dg, tt_diff_s, g_u_high) + d_dx_dS_dg_high * dg_dt_high;
    d_dt_dS_dg_high = (-1) * (k_step.^2) * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high) * (1) * du_dt(ii);
    d_dx_dt_dS_dg_high = 2 * k_step.^3 * dg_dx_high * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high)^2 * (1) * du_dt(ii) + ...
                         (-1) * k_step.^3 * dg_dx_high * sech(k_step * g_u_high)^4 * (1) * du_dt(ii) + ...
                         (-1) * k_step.^2 * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high) * (1) * d_dx_du_dt(:,ii);
    d_dx_dg_dx_high = (1) * squeeze(ddu_ddx(:,ii,:));
                     
    
    jac_term_1 = jac_term_1 + d_dx_dt_dg_dxd_low * 2 * g_u_low * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              d_dt_dg_dxd_low * 2 * dg_dx_low' * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              d_dt_dg_dxd_low * 2 * g_u_low * dS_dx_low';
                          
    jac_term_1 = jac_term_1 + d_dx_dt_dg_dxd_high * 2 * g_u_high * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              d_dt_dg_dxd_high * 2 * dg_dx_high' * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              d_dt_dg_dxd_high * 2 * g_u_high * dS_dx_high';
                          
    jac_term_2 = jac_term_2 + d_dx_dg_dxd_low * 2 * dg_dt_low * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              dg_dxd_low * 2 * (-1) * d_dx_du_dt(:,ii)' * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              dg_dxd_low * 2 * dg_dt_low * dS_dx_low';
                          
    jac_term_2 = jac_term_2 + d_dx_dg_dxd_high * 2 * dg_dt_high * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              dg_dxd_high * 2 * (1) * d_dx_du_dt(:,ii)' * subs(step_fun_s, tt_diff_s, g_u_high) + ...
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
                              dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * 2 * g_u_low * (-1) * d_dx_du_dt(:,ii)';
      
    jac_term_6 = jac_term_6 + d_dx_dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * g_u_high * dg_dt_high + ...
                              dg_dxd_high * d_dx_dS_dg_high' * 2 * g_u_high * dg_dt_high + ...
                              dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * dg_dx_high' * dg_dt_high + ...
                              dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * g_u_high * (1) * d_dx_du_dt(:,ii)';
      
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

simplify(d_dx_dt_db_dxd_sym - d_dx_dt_db_dxd_ana)

db_dx_sym = jacobian(b, x_s).';
d_dx_db_dx_sym = jacobian(db_dx_sym, x_s);

d_dx_db_dx_ana = k_cons * (jac_term_7 + jac_term_8);

simplify(d_dx_db_dx_sym - d_dx_db_dx_ana)


barrier_contribution = d_dt_db_dxd_sym - db_dx_sym;
d_dx_barrier_contribution_sym = jacobian(barrier_contribution, x_s);

d_dx_barrier_contribution_ana = d_dx_dt_db_dxd_ana - d_dx_db_dx_ana;

simplify(d_dx_barrier_contribution_sym - d_dx_barrier_contribution_ana)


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
    
    g_u_low = -umax_s(ii) - u_s(ii);
    d_dxd_dt_dg_dxd_low = sym(zeros(2*NB,2*NB));
    d_dxd_dt_dg_dxd_low(1+NB:2*NB,:) = (-1) * squeeze(dHdot_dxd(:,ii,:));
    d_dxd_dg_dx_low = (-1) * squeeze(d_dxd_du_dx(:,ii,:));
    dg_dx_low = (-1) * du_dx(:,ii);
    dg_dxd_low = (-1) * du_dxd(:,ii);
    d_dt_dg_dxd_low = (-1) * d_dt_du_dxd(:,ii);
    dS_dxd_low = subs(dS_dg, tt_diff_s, g_u_low) * (-1) * du_dxd(:,ii);
    dg_dt_low = (-1) * du_dt(ii);
    d_dxd_dg_dt_low = (-1) * d_dxd_du_dt(:,ii);
    dS_dt_low = subs(dS_dg, tt_diff_s, g_u_low) * (-1) * du_dt(ii);
    d_dxd_dS_dg_low = subs(ddS_ddg, tt_diff_s, g_u_low) * dg_dxd_low;
    d_dt_dS_dg_low = (-1) * (k_step.^2) * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low) * (-1) * du_dt(ii);
    d_dxd_dS_dt_low = d_dxd_dS_dg_low * (-1) * du_dt(ii) + d_dxd_du_dt(:,ii) * (-1) * subs(dS_dg, tt_diff_s, g_u_low);
    d_dxd_dt_dS_dg_low = 2 * k_step.^3 * dg_dxd_low * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low)^2 * (-1) * du_dt(ii) + ...
                        (-1) * k_step.^3 * dg_dxd_low * sech(k_step * g_u_low)^4 * (-1) * du_dt(ii) + ...
                        (-1) * k_step.^2 * sech(k_step * g_u_low)^2 * tanh(k_step * g_u_low) * (-1) * d_dxd_du_dt(:,ii);
    
    
    
    g_u_high = u_s(ii) - umax_s(ii);
    d_dxd_dt_dg_dxd_high = sym(zeros(2*NB,2*NB));
    d_dxd_dt_dg_dxd_high(1+NB:2*NB,:) = (1) * squeeze(dHdot_dxd(:,ii,:));
    d_dxd_dg_dx_high = (1) * squeeze(d_dxd_du_dx(:,ii,:));
    dg_dx_high = (1) * du_dx(:,ii);
    dg_dxd_high = (1) * du_dxd(:,ii);
    d_dt_dg_dxd_high = (1) * d_dt_du_dxd(:,ii);
    dS_dxd_high = subs(dS_dg, tt_diff_s, g_u_high) * (1) * du_dxd(:,ii);
    dg_dt_high = (1) * du_dt(ii);
    d_dxd_dg_dt_high = (1) * d_dxd_du_dt(:,ii);
    dS_dt_high = subs(dS_dg, tt_diff_s, g_u_high) * (1) * du_dt(ii);
    d_dxd_dS_dg_high = subs(ddS_ddg, tt_diff_s, g_u_high) * dg_dxd_high;
    d_dt_dS_dg_high = (-1) * (k_step.^2) * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high) * (1) * du_dt(ii);
    d_dxd_dS_dt_high = d_dxd_dS_dg_high * (1) * du_dt(ii) + d_dxd_du_dt(:,ii) * (1) * subs(dS_dg, tt_diff_s, g_u_high);
    d_dxd_dt_dS_dg_high = 2 * k_step.^3 * dg_dxd_high * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high)^2 * (1) * du_dt(ii) + ...
                         (-1) * k_step.^3 * dg_dxd_high * sech(k_step * g_u_high)^4 * (1) * du_dt(ii) + ...
                         (-1) * k_step.^2 * sech(k_step * g_u_high)^2 * tanh(k_step * g_u_high) * (1) * d_dxd_du_dt(:,ii);
    
    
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
                              dg_dxd_high * subs(dS_dg, tt_diff_s, g_u_high) * 2 * g_u_high * (1) * d_dxd_du_dt(:,ii)';
                          
    jac_term_6 = jac_term_6 + dg_dxd_low * d_dxd_dS_dg_low' * 2 * g_u_low * dg_dt_low + ...
                              dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * 2 * dg_dxd_low' * dg_dt_low + ...
                              dg_dxd_low * subs(dS_dg, tt_diff_s, g_u_low) * 2 * g_u_low * (-1) * d_dxd_du_dt(:,ii)';
                          
    jac_term_7 = jac_term_7 + d_dxd_dg_dx_high * 2 * g_u_high * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              dg_dx_high * 2 * dg_dxd_high' * subs(step_fun_s, tt_diff_s, g_u_high) + ...
                              dg_dx_high * 2 * g_u_high * dS_dxd_high';
                          
    jac_term_7 = jac_term_7 + d_dxd_dg_dx_low * 2 * g_u_low * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              dg_dx_low * 2 * dg_dxd_low' * subs(step_fun_s, tt_diff_s, g_u_low) + ...
                              dg_dx_low * 2 * g_u_low * dS_dxd_low';
                          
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

simplify(d_dxd_dt_db_dxd_sym - d_dxd_dt_db_dxd_ana)

db_dx_sym = jacobian(b, x_s).';
d_dxd_db_dx_sym = jacobian(db_dx_sym, xd_s);

d_dxd_db_dx_ana = k_cons * (jac_term_7 + jac_term_8);

simplify(d_dxd_db_dx_sym - d_dxd_db_dx_ana)


barrier_contribution = d_dt_db_dxd_sym - db_dx_sym;
d_dxd_barrier_contribution_sym = jacobian(barrier_contribution, xd_s);

d_dxd_barrier_contribution_ana = d_dxd_dt_db_dxd_ana - d_dxd_db_dx_ana;

simplify(d_dxd_barrier_contribution_sym - d_dxd_barrier_contribution_ana)



%% 

% g_u = u_s(1) - umax_s(1);
% dg_dxd_sym = jacobian(g_u, xd_s)';
% dg_dxd_sym_f = subs(dg_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);

% du_dxd_ana = [zeros(NB,NB); H_s];
% dg_dxd_ana = (1) * du_dxd_ana(:,1);
% d_dt_dg_dxd_sym_f = diff(dg_dxd_sym_f, t);
% d_dt_dg_dxd_sym = subs(d_dt_dg_dxd_sym_f, diff_vars, new_vars);
% d_dx_dt_dg_dxd_sym = jacobian(d_dt_dg_dxd_sym, x_s);
% 
% d_dx_dt_dg_dxd_ana = sym(zeros(2*NB,2*NB));
% d_dx_H_dot = zeros(NB,NB);
% d_dx_H_dot_2 = zeros(NB,NB);
% 
% for i = 1:length(xd_s(1:NB))
%     d_dx_H_dot = d_dx_H_dot + horzcat(ddH_ddq(:,1,1,i), ddH_ddq(:,1,2,i)) * xd_s(i);
%     d_dx_H_dot_2 = d_dx_H_dot_2 + horzcat(ddH_ddq(:,2,1,i), ddH_ddq(:,2,2,i)) * xd_s(i);
% end
% 
% d_dx_dt_dg_dxd_ana(3:4,1:2) = d_dx_H_dot;
% 
% simplify(d_dx_dt_dg_dxd_sym - d_dx_dt_dg_dxd_ana)


%%

% dHdot_dxd_sym = jacobian(H_dot(:,1), xd_s);
% dHdot_dxd_ana = sym(zeros(NB,2*NB));
% dHdot_dxd_ana(:,1:2) = squeeze(dH_dq(:,1,:));

g_u = -umax_s(1) - u_s(1);
dg_dxd_sym = jacobian(g_u, xd_s)';
dg_dxd_sym_f = subs(dg_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);

d_dt_dg_dxd_sym_f = diff(dg_dxd_sym_f, t);
d_dt_dg_dxd_sym = subs(d_dt_dg_dxd_sym_f, diff_vars, new_vars);

d_dt_du_dxd_ana = [zeros(NB,NB); H_dot];
d_dt_dg_dxd_ana = (-1) * d_dt_du_dxd_ana(:,1);


term_1 = d_dt_dg_dxd_sym * 2 * g_u * step_fun(-umax_s(1), u_s(1));
d_dxd_term_1_sym = jacobian(term_1, xd_s);

dHdot_dxd_ana = sym(zeros(NB,2*NB));
dHdot_dxd_ana(:,1:2) = squeeze(dH_dq(:,1,:));

d_dxd_dt_dg_dxd_ana = sym(zeros(2*NB,2*NB));
d_dxd_dt_dg_dxd_ana(3:4,:) = (-1) * dHdot_dxd_ana;

du_dxd_ana = [zeros(NB,NB); H_s];
dS_dg = diff(step_fun_s, tt_diff_s);
dg_dxd_ana = (-1) * du_dxd_ana(:,1);
dS_dxd_ana = dg_dxd_ana * subs(dS_dg, tt_diff_s, g_u);

d_dxd_term_1_ana = d_dxd_dt_dg_dxd_ana * 2 * g_u * subs(step_fun_s, tt_diff_s, g_u) + ...
                  d_dt_dg_dxd_ana * 2 * dg_dxd_ana.' * subs(step_fun_s, tt_diff_s, g_u) + ...
                  d_dt_dg_dxd_ana * 2 * g_u * dS_dxd_ana.';
              
simplify(d_dxd_term_1_sym - d_dxd_term_1_ana)

%%
dCdot_dxdp1 = jacobian(C_dot, xd_s(1:NB))';
dCdot_dxdp2 = jacobian(C_dot, xd_s(NB+1:2*NB))';
dCdot_dxd = [dCdot_dxdp1; dCdot_dxdp2];

dHdot_dxd_full_ana = sym(zeros(NB,NB,2*NB));
dHdot_dxd_full_ana(:,:,1:2) = dH_dq;

temp_term_1 = sym(zeros(NB,1,2*NB));
dxdp2_dxd_ana = sym(zeros(NB,1,2*NB));
dxdp2_dxd_ana(:,:,3:4) = eye(2);


for i = 1:length(x_s)
    temp_term_1(:,:,i) = dHdot_dxd_full_ana(:,:,i) * xd_s(1+NB:2*NB) + H_dot * dxdp2_dxd_ana(:,:,i);
end

d_dxd_du_dt_ana = squeeze(temp_term_1)' + dCdot_dxd;

d_dxd_du_dt_sym = jacobian(du_dt, xd_s)';

simplify(d_dxd_du_dt_sym - d_dxd_du_dt_ana)

%%

term_2 = dg_dxd_sym * 2 * (-1) * du_dt(1) * subs(step_fun_s, tt_diff_s, g_u);
d_dxd_term_2_sym = jacobian(term_2, xd_s);

d_dxd_term_2_ana = dg_dxd_ana * 2 * (-1) * d_dxd_du_dt_ana(:,1)' * subs(step_fun_s, tt_diff_s, g_u) + ...
                   dg_dxd_ana * 2 * (-1) * du_dt(1) * dS_dxd_ana';
               
simplify(d_dxd_term_2_sym - d_dxd_term_2_ana)

%%
S_sym_f = subs(step_fun(-umax_s(1), u_s(1)), [x_s; xd_s], [X_t; Xd_t]);
dS_dt_sym_f = diff(S_sym_f, t);
dS_dt_sym = subs(dS_dt_sym_f, diff_vars, new_vars);
dS_dt_ana = subs(dS_dg, tt_diff_s, g_u) * (-1) * du_dt(1);

ddS_ddg_ana = (-1) * k_step.^2 * (tanh(k_step * g_u) - tanh(k_step * g_u)^3);
d_dxd_dS_dg_ana = ddS_ddg_ana * dg_dxd_ana;
d_dxd_dS_dg_sym = jacobian(subs(dS_dg, tt_diff_s, g_u), xd_s)';

d_dxd_dS_dt_ana = d_dxd_dS_dg_ana * du_dt(1) * (-1) + d_dxd_du_dt_ana(:,1) * (-1) * subs(dS_dg, tt_diff_s, g_u);
d_dxd_dS_dt_sym = jacobian(dS_dt_sym, xd_s)';

term_3 = dg_dxd_sym * 2 * g_u * dS_dt_sym;
d_dxd_term_3_sym = jacobian(term_3, xd_s);

d_dxd_term_3_ana = dg_dxd_ana * 2 * dg_dxd_ana' * dS_dt_ana + ...
                   dg_dxd_ana * 2 * g_u * d_dxd_dS_dt_ana(:,1)';
               
               
simplify(d_dxd_term_3_sym - d_dxd_term_3_ana)
               


%%

term_4 = d_dt_dg_dxd_sym * subs(dS_dg, tt_diff_s, g_u) * g_u.^2;
d_dxd_term_4_sym = jacobian(term_4, xd_s);

d_dxd_term_4_ana = d_dxd_dt_dg_dxd_ana * subs(dS_dg, tt_diff_s, g_u) * g_u.^2 + ...
                   d_dt_dg_dxd_ana * d_dxd_dS_dg_ana' * g_u.^2 + ...
                   d_dt_dg_dxd_ana * subs(dS_dg, tt_diff_s, g_u) * 2 * g_u * dg_dxd_ana';
               
simplify(d_dxd_term_4_sym - d_dxd_term_4_ana)

%%

dS_dg_f = subs(dS_dg, tt_diff_s, -umax_s(1) - u_s(1));
dS_dg_f = subs(dS_dg_f, [x_s; xd_s], [X_t; Xd_t]);
d_dt_dS_dg_f = diff(dS_dg_f, t);
d_dt_dS_dg_sym = subs(d_dt_dS_dg_f, diff_vars, new_vars);

d_dxd_dt_dS_dg_sym = jacobian(d_dt_dS_dg_sym, xd_s)';

d_dt_dS_dg_ana = (-1) * k_step * sech(k_step*g_u)^2 * tanh(k_step*g_u) * (-1) * k_step * du_dt(1);
d_dxd_dt_dS_dg_ana = 2 * (k_step.^3) * dg_dxd_ana * sech(k_step * g_u)^2 * tanh(k_step * g_u)^2 * (-1) * du_dt(1) + ...
                    (-1) * (k_step.^3) * dg_dxd_ana * sech(k_step * g_u)^4 * (-1) * du_dt(1) + ...
                    (-1) * (k_step.^2) * sech(k_step * g_u)^2 * tanh(k_step * g_u) * (-1) * d_dxd_du_dt_ana(:,1);

term_5 = dg_dxd_sym * d_dt_dS_dg_sym * g_u.^2;
d_dxd_term_5_sym = jacobian(term_5, xd_s);

d_dxd_term_5_ana = dg_dxd_ana * d_dxd_dt_dS_dg_ana' * g_u.^2 + ...
                   dg_dxd_ana * d_dt_dS_dg_ana * 2 * g_u * dg_dxd_ana';
               
simplify(d_dxd_term_5_sym - d_dxd_term_5_ana)

%%

term_6 = dg_dxd_sym * subs(dS_dg, tt_diff_s, g_u) * 2 * g_u * (-1) * du_dt(1);

d_dxd_term_6_sym = jacobian(term_6, xd_s);

d_dxd_term_6_ana = dg_dxd_ana * d_dxd_dS_dg_ana' * 2 * g_u * (-1) * du_dt(1) + ...
                   dg_dxd_ana * subs(dS_dg, tt_diff_s, g_u) * 2 * dg_dxd_ana' * (-1) * du_dt(1) + ...
                   dg_dxd_ana * subs(dS_dg, tt_diff_s, g_u) * 2 * g_u * (-1) * d_dxd_du_dt_ana(:,1)';
               
simplify(d_dxd_term_6_sym - d_dxd_term_6_ana)

%%

d_dxd_du_dx = sym(zeros(2*NB,NB,2*NB));

for ii = 1:length(x_s(1:NB))
    d_dxd_du_dx(:,ii,:) = jacobian(du_dx(:,ii), xd_s);
end

d_dxd_dg_dx_ana = (-1) * squeeze(d_dxd_du_dx(:,1,:));

term_7 = (-1) * du_dx(:,1) * 2 * g_u * subs(step_fun_s, tt_diff_s, g_u);

d_dxd_term_7_sym = jacobian(term_7, xd_s);

d_dxd_dg_dx_sym = jacobian(du_dx(:,1), xd_s);
dS_dxd_sym = jacobian(subs(step_fun_s, tt_diff_s, g_u), xd_s)';

d_dxd_term_7_ana = d_dxd_dg_dx_ana * 2 * g_u * subs(step_fun_s, tt_diff_s, g_u) + ...
                   (-1) * du_dx(:,1) * 2 * (-1) * du_dxd(:,1)' * subs(step_fun_s, tt_diff_s, g_u) + ...
                   (-1) * du_dx(:,1) * 2 * g_u * dS_dxd_ana';
               
simplify(d_dxd_term_7_sym - d_dxd_term_7_ana)

%%

term_8 = (-1) * du_dx(:,1) * subs(dS_dg, tt_diff_s, g_u) * g_u.^2;

d_dxd_term_8_sym = jacobian(term_8, xd_s);

d_dxd_term_8_ana = d_dxd_dg_dx_ana * subs(dS_dg, tt_diff_s, g_u) * g_u.^2 + ...
                   (-1) * du_dx(:,1) * d_dxd_dS_dg_ana' * g_u.^2 + ...
                   (-1) * du_dx(:,1) * subs(dS_dg, tt_diff_s, g_u) * 2 * g_u * dg_dxd_ana';
               
simplify(d_dxd_term_8_sym - d_dxd_term_8_ana)

%%
b_temp = b_up(u_s(1), umax_s(1));

db_dxd_sym = jacobian(b_temp, xd_s).';
db_dxd_sym_f = subs(db_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
d_dt_db_dxd_sym_f = diff(db_dxd_sym_f, t);
d_dt_db_dxd_sym = subs(d_dt_db_dxd_sym_f, diff_vars, new_vars);

db_dx_sym = jacobian(b_temp, x_s).';

% d_dxd_db_dx_sym = jacobian(db_dx_sym, xd_s);
% d_dxd_db_dx_ana = k_cons * (d_dxd_term_7_ana + d_dxd_term_8_ana);
% 
% simplify(d_dxd_db_dx_sym - d_dxd_db_dx_ana)

% d_dxd_dt_db_dxd_sym = jacobian(d_dt_db_dxd_sym, xd_s);
% d_dxd_dt_db_dxd_ana = k_cons * (d_dxd_term_1_ana + d_dxd_term_2_ana + d_dxd_term_3_ana + d_dxd_term_4_ana + d_dxd_term_5_ana + d_dxd_term_6_ana);
% 
% simplify(d_dxd_dt_db_dxd_sym - d_dxd_dt_db_dxd_ana)

barrier_contribution = d_dt_db_dxd_sym - db_dx_sym;
d_dx_barrier_contribution_sym = jacobian(barrier_contribution, xd_s);

d_dx_barrier_contribution_ana = k_cons * ((d_dxd_term_1_ana + d_dxd_term_2_ana + d_dxd_term_3_ana + d_dxd_term_4_ana + d_dxd_term_5_ana + d_dxd_term_6_ana) - (d_dxd_term_7_ana + d_dxd_term_8_ana));


simplify(d_dx_barrier_contribution_sym - d_dx_barrier_contribution_ana)

%%

% d_dx_dg_dxd_sym = jacobian(dg_dxd_sym, x_s);
% 
% d_dx_dg_dxd_ana = sym(zeros(2*NB,2*NB));
% d_dx_H = horzcat(dH_dq(:,1,1), dH_dq(:,1,2));
% d_dx_dg_dxd_ana(3:4,1:2) = (1) * d_dx_H;
% 
% simplify(d_dx_dg_dxd_sym - d_dx_dg_dxd_ana)


%%
% du_dt = H_dot * xd_s(NB+1:2*NB) + H_s * xdd_s(NB+1:2*NB) + C_dot;
% 
% d_dx_H_dot_full = sym(zeros(NB,NB,2*NB));
% d_dx_H_full = sym(zeros(NB,NB,2*NB));
% 
% d_dx_H_dot_full(:,:,1) = horzcat(d_dx_H_dot(:,1), d_dx_H_dot_2(:,1));
% d_dx_H_dot_full(:,:,2) = horzcat(d_dx_H_dot(:,2), d_dx_H_dot_2(:,2));
% d_dx_H_full(:,:,1) = dH_dq(:,:,1);
% d_dx_H_full(:,:,2) = dH_dq(:,:,2);
% 
% temp_term_1 = sym(zeros(NB,1,2*NB));
% temp_term_1(:,:,1) = d_dx_H_dot_full(:,:,1) * xd_s(NB+1:2*NB);
% temp_term_1(:,:,2) = d_dx_H_dot_full(:,:,2) * xd_s(NB+1:2*NB);
% 
% temp_term_2 = sym(zeros(NB,1,2*NB));
% temp_term_2(:,:,1) = d_dx_H_full(:,:,1) * xdd_s(NB+1:2*NB);
% temp_term_2(:,:,2) = d_dx_H_full(:,:,2) * xdd_s(NB+1:2*NB);
% 
% d_dx_du_dt_sym = jacobian(du_dt, x_s)';
% 
% d_dx_du_dt_ana = squeeze(temp_term_1)' + squeeze(temp_term_2)' + dCdot_dx;
% 
% simplify(d_dx_du_dt_sym - d_dx_du_dt_ana)

%%



% g_f_sym = subs(u_s(1) - umax_s(1), [x_s; xd_s], [X_t; Xd_t]);
% dg_dt_f_sym = diff(g_f_sym, t);
% dg_dt_sym = subs(dg_dt_f_sym, diff_vars, new_vars);
% term_2 = dg_dxd_sym * 2 * dg_dt_sym * step_fun(u_s(1), umax_s(1));
% d_dx_term_2_sym = jacobian(term_2, x_s);
% 
% dg_dt_ana = (1) * du_dt(1);
% 
% d_dx_term_2_ana = d_dx_dg_dxd_ana * 2 * dg_dt_ana * subs(step_fun_s, tt_diff_s, g_u) + ...
%                   dg_dxd_ana * 2 * (1) * d_dx_du_dt_ana(:,1)' * subs(step_fun_s, tt_diff_s, g_u) + ...
%                   dg_dxd_ana * 2 * dg_dt_ana * dS_dx_ana';
%               
% simplify(d_dx_term_2_sym - d_dx_term_2_ana)

%%

% d_dx_dS_dg_sym = jacobian(subs(dS_dg, tt_diff_s, u_s(1) - umax_s(1)), x_s)';
% 
% ddS_ddg_ana = (-1) * k_step.^2 * (tanh(k_step * g_u) - tanh(k_step * g_u)^3);
% d_dx_dS_dg_ana = dg_dx_ana * ddS_ddg_ana;
% 
% 
% simplify(d_dx_dS_dg_sym - d_dx_dS_dg_ana)

%%
% S_sym_f = subs(step_fun(u_s(1), umax_s(1)), [x_s; xd_s], [X_t; Xd_t]);
% dS_dt_sym_f = diff(S_sym_f, t);
% dS_dt_sym = subs(dS_dt_sym_f, diff_vars, new_vars);
% dS_dt_ana = subs(dS_dg, tt_diff_s, g_u) * dg_dt_ana;
% 
% d_dx_dS_dt_sym = jacobian(dS_dt_sym, x_s)';
% 
% d_dx_dS_dt_ana = (1) * d_dx_du_dt_ana(:,1) * subs(dS_dg, tt_diff_s, g_u) + d_dx_dS_dg_ana * dg_dt_ana;
% 
% simplify(d_dx_dS_dt_sym - d_dx_dS_dt_ana)

%%

% term_3 = dg_dxd_sym * 2 * g_u * dS_dt_sym;
% d_dx_term_3_sym = jacobian(term_3, x_s);
% 
% d_dx_term_3_ana = d_dx_dg_dxd_ana * 2 * g_u * dS_dt_ana + ...
%                   dg_dxd_ana * 2 * dg_dx_ana' * dS_dt_ana + ...
%                   dg_dxd_ana * 2 * g_u * d_dx_dS_dt_ana';
% 
% simplify(d_dx_term_3_sym - d_dx_term_3_ana)

%%


% term_4 = d_dt_dg_dxd_sym * subs(dS_dg, tt_diff_s, g_u) * g_u.^2;
% d_dx_term_4_sym = jacobian(term_4, x_s);
% 
% d_dx_term_4_ana = d_dx_dt_dg_dxd_ana * subs(dS_dg, tt_diff_s, g_u) * g_u.^2 + ...
%                   d_dt_dg_dxd_ana * d_dx_dS_dg_ana' * g_u.^2 + ...
%                   d_dt_dg_dxd_ana * subs(dS_dg, tt_diff_s, g_u) * dg_dx_ana' * 2 * g_u;
% 
% simplify(d_dx_term_4_sym - d_dx_term_4_ana)

%%

% dS_dg_f = subs(dS_dg, tt_diff_s, u_s(1) - umax_s(1));
% dS_dg_f = subs(dS_dg_f, [x_s; xd_s], [X_t; Xd_t]);
% d_dt_dS_dg_f = diff(dS_dg_f, t);
% d_dt_dS_dg_sym = subs(d_dt_dS_dg_f, diff_vars, new_vars);
% 
% d_dx_dt_dS_dg_sym = jacobian(d_dt_dS_dg_sym, x_s)';
% 
% d_dt_dS_dg_ana = (-1) * k_step * sech(k_step*g_u)^2 * tanh(k_step*g_u) * (1) * k_step * du_dt(1);
% d_dx_dt_dS_dg_ana = 2 * (k_step.^3) * dg_dx_ana * sech(k_step * g_u)^2 * tanh(k_step * g_u)^2 * (1) * du_dt(1) + ...
%                     (-1) * (k_step.^3) * dg_dx_ana * sech(k_step * g_u)^4 * (1) * du_dt(1) + ...
%                     (-1) * (k_step.^2) * sech(k_step * g_u)^2 * tanh(k_step * g_u) * (1) * d_dx_du_dt_ana(:,1);
% 
%     
% 
% simplify(d_dx_dt_dS_dg_sym - d_dx_dt_dS_dg_ana)

%%

term_5 = dg_dxd_sym * d_dt_dS_dg_sym * g_u.^2;
d_dx_term_5_sym = jacobian(term_5, x_s);

d_dx_term_5_ana = d_dx_dg_dxd_ana * d_dt_dS_dg_ana * g_u.^2 + ...
                  dg_dxd_ana * d_dx_dt_dS_dg_ana' * g_u.^2 + ...
                  dg_dxd_ana * d_dt_dS_dg_ana * dg_dx_ana' * 2 * g_u;
              
simplify(d_dx_term_5_sym - d_dx_term_5_ana)

%%

term_6 = dg_dxd_sym * subs(dS_dg, tt_diff_s, g_u) * 2 * g_u * dg_dt_sym;
d_dx_term_6_sym = jacobian(term_6, x_s);

d_dx_term_6_ana = d_dx_dg_dxd_ana * subs(dS_dg, tt_diff_s, g_u) * 2 * g_u * dg_dt_ana + ...
                  dg_dxd_ana * d_dx_dS_dg_ana' * 2 * g_u * dg_dt_ana + ...
                  dg_dxd_ana * subs(dS_dg, tt_diff_s, g_u) * 2 * dg_dx_ana' * dg_dt_ana + ...
                  dg_dxd_ana * subs(dS_dg, tt_diff_s, g_u) * 2 * g_u * (1) * d_dx_du_dt_ana(:,1)';

%simplify(d_dx_term_6_sym - d_dx_term_6_ana)

%%

b = b_up(u_s(1), umax_s(1));

db_dxd_sym = jacobian(b, xd_s).';
db_dxd_sym_f = subs(db_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
d_dt_db_dxd_sym_f = diff(db_dxd_sym_f, t);
d_dt_db_dxd_sym = subs(d_dt_db_dxd_sym_f, diff_vars, new_vars);
d_dt_db_dxd_ana = k_cons * (term_1 + term_2 + term_3 + term_4 + term_5 + term_6);

d_dx_dt_db_dxd_sym = jacobian(d_dt_db_dxd_sym, x_s);

d_dx_dt_db_dxd_ana = k_cons * (d_dx_term_1_ana + d_dx_term_2_ana + d_dx_term_3_ana + d_dx_term_4_ana + d_dx_term_5_ana + d_dx_term_6_ana);

simplify(d_dx_dt_db_dxd_sym - d_dx_dt_db_dxd_ana)


%%
d_dx_dg_dx = jacobian(dg_dx_sym, x_s);

term_7 = dg_dx_sym * 2 * g_u * subs(step_fun_s, tt_diff_s, g_u);
d_dx_term_7_sym = jacobian(term_7, x_s);

d_dx_term_7_ana = d_dx_dg_dx * 2 * g_u * subs(step_fun_s, tt_diff_s, g_u) + ...
                  dg_dx_ana * 2 * dg_dx_ana' * subs(step_fun_s, tt_diff_s, g_u) + ...
                  dg_dx_ana * 2 * g_u * du_dx(:,1)' * (1) * subs(dS_dg, tt_diff_s, g_u);
              
simplify(d_dx_term_7_sym - d_dx_term_7_ana)

%%

term_8 = dg_dx_sym * subs(dS_dg, tt_diff_s, g_u) * g_u.^2;

d_dx_term_8_sym = jacobian(term_8, x_s);

d_dx_term_8_ana = d_dx_dg_dx * subs(dS_dg, tt_diff_s, g_u) * g_u.^2 + ...
                  dg_dx_ana * d_dx_dS_dg_ana' * g_u.^2 + ...
                  dg_dx_ana * subs(dS_dg, tt_diff_s, g_u) * dg_dx_ana' * 2 * g_u;
              
simplify(d_dx_term_8_sym - d_dx_term_8_ana)


%%

db_dx_sym = jacobian(b, x_s).';
d_dx_db_dx_sym = jacobian(db_dx_sym, x_s);

d_dx_db_dx_ana = k_cons * (d_dx_term_7_ana + d_dx_term_8_ana);
simplify(d_dx_db_dx_sym - d_dx_db_dx_ana)


%% final check

% barrier_contribution = d_dt_db_dxd_sym - db_dx_sym;
% d_dx_barrier_contribution_sym = jacobian(barrier_contribution, x_s);
% 
% d_dx_barrier_contribution_ana = d_dx_dt_db_dxd_ana - d_dx_db_dx_ana;
% 
% simplify(d_dx_barrier_contribution_sym - d_dx_barrier_contribution_ana)
%% Building analytical d_dt_db_dxd

cons_idx = [1];

dt_db_dxd_ana = zeros(2*NB,1);

du_dxd = [zeros(NB,NB); H_s];
dt_du_dxd = [zeros(NB,NB); H_dot];
du_dt = H_dot * xd_s(NB+1:2*NB) + H_s * xdd_s(NB+1:2*NB) + C_dot;

for ii = 1:length(cons_idx)
    umin_temp = - umax_s(cons_idx(ii));
    umax_temp = umax_s(cons_idx(ii));
    u_temp = u_s(cons_idx(ii));
    
    g_u_low = umin_temp - u_temp;
    g_u_high = u_temp - umax_temp;
    
    dS_dg = diff(step_fun_s, tt_diff_s);
    
%     dt_dg_dxd_low = (-1) * dt_du_dxd(:,cons_idx(ii));
%     dg_dxd_low = (-1) * du_dxd(:,cons_idx(ii));
%     dt_dS_dg_low = (-k_step) * (sech(k_step * g_u_low)).^2 * tanh(k_step * g_u_low) * (-1) * k_step * du_dt(cons_idx(ii));
%     dg_dt_low = (-1) * du_dt(cons_idx(ii));
%     dS_dt_low = dg_dt_low * subs(dS_dg, tt_diff_s, g_u_low);
    
    dt_dg_dxd_high = (1) * dt_du_dxd(:,cons_idx(ii));
    dg_dxd_high = (1) * du_dxd(:,cons_idx(ii));
    dt_dS_dg_high = (-k_step) * (sech(k_step * g_u_high)).^2 * tanh(k_step * g_u_high) * (1) * k_step * du_dt(cons_idx(ii));
    dg_dt_high = (1) * du_dt(cons_idx(ii));
    dS_dt_high = dg_dt_high * subs(dS_dg, tt_diff_s, g_u_high);
    
%     dt_db_dxd_ana = dt_db_dxd_ana + k_cons * ((2 * dg_dt_low * dg_dxd_low * step_fun(umin_temp, u_temp) + 2 * g_u_low * dt_dg_dxd_low * step_fun(umin_temp, u_temp) + 2 * g_u_low * dg_dxd_low * dS_dt_low) + ...
%                 (dt_dS_dg_low * dg_dxd_low * g_u_low.^2 + subs(dS_dg, tt_diff_s, g_u_low) * dt_dg_dxd_low * g_u_low.^2 + subs(dS_dg, tt_diff_s, g_u_low) * dg_dxd_low * 2 * g_u_low * dg_dt_low));
            
    dt_db_dxd_ana = dt_db_dxd_ana + k_cons * ((2 * dg_dt_high * dg_dxd_high * step_fun(u_temp, umax_temp) + 2 * g_u_high * dt_dg_dxd_high * step_fun(u_temp, umax_temp) + 2 * g_u_high * dg_dxd_high * dS_dt_high) + ...
                (dt_dS_dg_high * dg_dxd_high * g_u_high.^2 + subs(dS_dg, tt_diff_s, g_u_high) * dt_dg_dxd_high * g_u_high.^2 + subs(dS_dg, tt_diff_s, g_u_high) * dg_dxd_high * 2 * g_u_high * dg_dt_high));
end

%simplify(dt_db_dxd_ana - d_dt_db_dxd_ana)
simplify(dt_db_dxd_ana - d_dt_db_dxd_sym)

%% Build symbolic d_dt_db_dxd

db_dxd_sym = jacobian(b, xd_s).';
db_dxd_sym_f = subs(db_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
dt_db_dxd_sym_f = diff(db_dxd_sym_f, t);
dt_db_dxd_sym = subs(dt_db_dxd_sym_f, diff_vars, new_vars);

%% Building symbolic Ginv*d/dt(dL_barr/dxd)
dL_cons_dxd_sym = jacobian(L_cons, xd_s).';
dL_cons_dxd_f_sym = subs(dL_cons_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
dt_dL_cons_dxd_f_sym = diff(dL_cons_dxd_f_sym, t);

dt_dL_cons_dxd_sym = subs(dt_dL_cons_dxd_f_sym, diff_vars, new_vars);
G_inv = inv(G);
p1_v2 = G_inv * dt_dL_cons_dxd_sym;

%% Building analytical Ginv*d/dt(dL_barr/dxd)
dL_dxd_ana = jacobian(L, xd_s).';
dL_dxd_f_ana = subs(dL_dxd_ana, [x_s; xd_s], [X_t; Xd_t]);
dt_dL_dxd_f_ana = diff(dL_dxd_f_ana, t);

dt_dL_dxd_ana = subs(dt_dL_dxd_f_ana, diff_vars, new_vars);
G_inv = inv(G);
p1_ana = G_inv * dt_dL_dxd_ana + G_inv * dt_db_dxd_ana;

%% Building symbolic Ginv*(dL_barr/dx)
dL_cons_dx_sym = jacobian(L_cons, x_s).';
p2_v2 = G_inv * dL_cons_dx_sym;

%% Building analytical Ginv*(dL_barr/dx)
dL_cons_dx_ana = jacobian(L, x_s).' + db_dx_ana;
p2_ana = G_inv * dL_cons_dx_ana;

%% verification
%simplify(db_dx_ana - db_dx_sym, 'Steps', 1) % verify db_dx
%simplify(db_dxd_ana - db_dxd_sym, 'Steps', 1) % verify db_dxd
%simplify(p1_v2 - p1_ana, "Steps", 1) % verify first term of AGHF
%simplify((p2_v2 - p2_ana), 'Steps', 1) % verify second term of AGHF
%simplify(dt_db_dxd_sym - dt_db_dxd_ana, 'Steps', 1)

%% Do final constrained AGHF symbolic
AGHF_RHS = p1_v2 - p2_v2;

%% Store analytical and symbolic db_dxd, Ginv*d/dt(dL_barr/dxd), db_dx
% fp_db_dxd_sym = "sym_generated/get_db_dxd_input_cons_symbolic.m";
% matlabFunction(db_dxd_sym, "File", fp_db_dxd_sym, "Vars", {k_cons, umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(3), xd_s(4)});
% 
% fp_db_dxd_ana = "sym_generated/get_db_dxd_input_cons_analytical.m";
% matlabFunction(db_dxd_ana, "File", fp_db_dxd_ana, "Vars", {k_cons, umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(3), xd_s(4)});
% 
% fp_G_inv_d_dt_dL_cons_dxd_sym = "sym_generated/get_G_inv_d_dt_dL_cons_dxd_symbolic.m";
% matlabFunction(p1_v2.', "Vars", {k_cons, umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(1), ...
%     xd_s(2), xd_s(3), xd_s(4),...
%     xdd_s(1),xdd_s(2),xdd_s(3),xdd_s(4)}, "File", fp_G_inv_d_dt_dL_cons_dxd_sym);
%
% fp_G_inv_d_dt_dL_cons_dxd_ana = "sym_generated/get_G_inv_d_dt_dL_cons_dxd_analytical.m";
% matlabFunction(p1_ana.', "Vars", {k_cons,umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(1), ...
%     xd_s(2), xd_s(3), xd_s(4),...
%     xdd_s(1),xdd_s(2),xdd_s(3),xdd_s(4)}, "File", fp_G_inv_d_dt_dL_cons_dxd_ana);
%
% fp_db_dx = "sym_generated/get_db_dx_input_cons.m";
% db_dx = jacobian(b, x_s).';
% matlabFunction(db_dx, "File", fp_db_dx, "Vars", {k_cons, umax_s, x_s, xd_s});

%% generate right-hand side AGHF
fp_AGHF_RHS = "sym_generated/get_AGHF_RHS.m";
AGHF_RHS_func = matlabFunction(AGHF_RHS, "Vars", {k, k_cons, x_s, xd_s, xdd_s, umax_s}, "File", fp_AGHF_RHS);

%% generate some unit tests
num_tests = 1000;
test_X = rand(2*NB, num_tests);
test_Xd = rand(2*NB, num_tests);
test_Xdd = rand(2*NB, num_tests);
test_Umax = zeros(NB, num_tests);
test_Umax(1,:) = 18;
test_Umax(2,:) = 3.5;
test_k_cons = 50000;
test_k = 50000;
test_U = zeros(NB, num_tests);
AGHF_RHS_res = zeros(2*NB, num_tests);

%% save in file
for ii = 1:num_tests
    test_U(:,ii) = subs(u_s, [x_s; xd_s], [test_X(:,ii); test_Xd(:,ii)]);
end


for ii = 1 : num_tests
    RHS_eval = AGHF_RHS_func(test_k, test_k_cons, test_X(:, ii), test_Xd(:, ii), test_Xdd(:, ii), test_Umax(:, ii));
    AGHF_RHS_res(:, ii) = RHS_eval;
end

fp_data = "../tests/matlab_files/data_aghf_input_constraints_const_k.mat";
save(fp_data, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "test_U", "AGHF_RHS_res");