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

%% Building b, symbolic and analytical db_dxd, symbolic and analytical db_dx

% enforce constraints on the input (torques for each joint)
cons_idx = [1, 2];

b = 0;

du_dxd = [zeros(NB,NB); H_s];
du_dx = jacobian(u_s, x_s).';

db_dxd_ana = zeros(NB*2, 1);
db_dx_ana = zeros(NB*2, 1);

for ii = 1:length(cons_idx)
    b = b + b_low(u_s(cons_idx(ii)), - umax_s(cons_idx(ii)));
    b = b + b_up(u_s(cons_idx(ii)), umax_s(cons_idx(ii)));

    umin_temp = - umax_s(cons_idx(ii));
    umax_temp = umax_s(cons_idx(ii));
    u_temp = u_s(cons_idx(ii));

    dS_dg = diff(step_fun_s);
    
    dg_dxd_ana_low = du_dxd(:,cons_idx(ii)) * -1;
    dg_dxd_ana_high = du_dxd(:, cons_idx(ii)) * 1;
    
    dg_dx_ana_low = du_dx(:, cons_idx(ii)) * -1;
    dg_dx_ana_high = du_dx(:, cons_idx(ii)) * 1;
    
    g_u_ana_low = umin_temp - u_temp;
    g_u_ana_high = u_temp - umax_temp;
    
    db_dxd_ana = db_dxd_ana + k_cons * (dg_dxd_ana_low * 2 * g_u_ana_low * step_fun(umin_temp, u_temp) + dg_dxd_ana_low * subs(dS_dg, tt_diff_s, g_u_ana_low) * (g_u_ana_low).^2);
    db_dxd_ana = db_dxd_ana + k_cons * (dg_dxd_ana_high * 2 * g_u_ana_high * step_fun(u_temp, umax_temp) + dg_dxd_ana_high * subs(dS_dg, tt_diff_s, g_u_ana_high) * (g_u_ana_high).^2);
    
    db_dx_ana = db_dx_ana + k_cons * (dg_dx_ana_low * 2 * g_u_ana_low * step_fun(umin_temp, u_temp) + dg_dx_ana_low * subs(dS_dg, tt_diff_s, g_u_ana_low) * (g_u_ana_low).^2);
    db_dx_ana = db_dx_ana + k_cons * (dg_dx_ana_high * 2 * g_u_ana_high * step_fun(u_temp, umax_temp) + dg_dx_ana_high * subs(dS_dg, tt_diff_s, g_u_ana_high) * (g_u_ana_high).^2);

end

L = (xd_s-Fd).'*G*(xd_s-Fd);
L_cons  = L + b;

db_dx_sym = jacobian(b, x_s).';
db_dxd_sym = jacobian(b, xd_s).';

%% Building analytical d_dt_db_dxd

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
    
    dt_dg_dxd_low = (-1) * dt_du_dxd(:,cons_idx(ii));
    dg_dxd_low = (-1) * du_dxd(:,cons_idx(ii));
    dt_dS_dg_low = (-k_step) * (sech(k_step * g_u_low)).^2 * tanh(k_step * g_u_low) * (-1) * k_step * du_dt(cons_idx(ii));
    dg_dt_low = (-1) * du_dt(cons_idx(ii));
    dS_dt_low = dg_dt_low * subs(dS_dg, tt_diff_s, g_u_low);
    
    dt_dg_dxd_high = (1) * dt_du_dxd(:,cons_idx(ii));
    dg_dxd_high = (1) * du_dxd(:,cons_idx(ii));
    dt_dS_dg_high = (-k_step) * (sech(k_step * g_u_high)).^2 * tanh(k_step * g_u_high) * (1) * k_step * du_dt(cons_idx(ii));
    dg_dt_high = (1) * du_dt(cons_idx(ii));
    dS_dt_high = dg_dt_high * subs(dS_dg, tt_diff_s, g_u_high);
    
    dt_db_dxd_ana = dt_db_dxd_ana + k_cons * ((2 * dg_dt_low * dg_dxd_low * step_fun(umin_temp, u_temp) + 2 * g_u_low * dt_dg_dxd_low * step_fun(umin_temp, u_temp) + 2 * g_u_low * dg_dxd_low * dS_dt_low) + ...
                (dt_dS_dg_low * dg_dxd_low * g_u_low.^2 + subs(dS_dg, tt_diff_s, g_u_low) * dt_dg_dxd_low * g_u_low.^2 + subs(dS_dg, tt_diff_s, g_u_low) * dg_dxd_low * 2 * g_u_low * dg_dt_low));
            
    dt_db_dxd_ana = dt_db_dxd_ana + k_cons * ((2 * dg_dt_high * dg_dxd_high * step_fun(u_temp, umax_temp) + 2 * g_u_high * dt_dg_dxd_high * step_fun(u_temp, umax_temp) + 2 * g_u_high * dg_dxd_high * dS_dt_high) + ...
                (dt_dS_dg_high * dg_dxd_high * g_u_high.^2 + subs(dS_dg, tt_diff_s, g_u_high) * dt_dg_dxd_high * g_u_high.^2 + subs(dS_dg, tt_diff_s, g_u_high) * dg_dxd_high * 2 * g_u_high * dg_dt_high));
end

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
simplify(p1_v2 - p1_ana, "Steps", 1) % verify first term of AGHF
simplify((p2_v2 - p2_ana), 'Steps', 1) % verify second term of AGHF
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
test_k_cons = rand(1, num_tests) .* 1e5;
test_k = rand(1, num_tests) .* 1e5;
test_U = zeros(NB, num_tests);
AGHF_RHS_res = zeros(2*NB, num_tests);

%% save in file
for ii = 1:num_tests
    test_U(:,ii) = subs(u_s, [x_s; xd_s], [test_X(:,ii); test_Xd(:,ii)]);
end


for ii = 1 : num_tests
    RHS_eval = AGHF_RHS_func(test_k(ii), test_k_cons(ii), test_X(:, ii), test_Xd(:, ii), test_Xdd(:, ii), test_Umax(:, ii));
    AGHF_RHS_res(:, ii) = RHS_eval;
end

fp_data = "../tests/matlab_files/data_aghf_input_constraints.mat";
save(fp_data, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "test_U", "AGHF_RHS_res");