% generate the AGHF dynamics for the double pendulum
% with constraints on all the states
% constraints formulation b(x) = k_cons * (g(x)^2) * S(g(x))
% NOTE: this is mostly a copy of
% /AGHF/symbolic_math_AGHF/symbolic_verify_NM_cons.mlx
% ("NM" in the name is a misnomer, it is actually NMT)

close all;
clear all;
% clc;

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
    % Commented a different way to the the same thing
    % eval("syms " + "x" + num2str(ii) + "(t)");
    % eval("syms " + "xd" + num2str(ii) + "(t)");
    % eval("syms " + "xdd" + num2str(ii) + "(t)");
    % X_t(ii) = eval("x" + num2str(ii) + "(t)");
    % Xd_t(ii) = eval("xd" + num2str(ii) + "(t)");
    % Xdd_t(ii) = eval("xdd" + num2str(ii) + "(t)");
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
%TODO need to modify G diag here
G_diag = blkdiag(diag(k*ones(NB,1)),diag(ones(NB,1)));
% G = diag([k k 1 1])

D_func = @(q) D_2link_Ac_cm(m_v, l_v, q);
Ce_func = @(q, qd) C_2link_Ac_cm(m_v, l_v, q, qd);
g_func = @(q) G_2link_Ac_cm(m_v, l_v, q);

D_s = D_func(x_s(1:NB));
Ce_s = Ce_func(x_s(1:NB), x_s(NB+1:2*NB));
g_s = g_func(x_s(1:NB));
C_s = Ce_s * x_s(NB+1:2*NB) + g_s;

Fd = simplify([x_s((NB+1):end); D_s\(-C_s)]);

F_bar_inv = blkdiag(eye(NB), D_s);
G = F_bar_inv' * G_diag * F_bar_inv;

%% Build constraint penalty function

syms k_cons

k_step = 50; % called "c" in my math notes
%calling c that shows how closely to the unit step function the function should act k_step
step_fun = @(tt,tt1) 0.5 + 0.5*tanh(k_step*(tt-tt1));

%constraint for lower bound of state constraints
b_low = @(x,xmin) k_cons*(xmin - x).^2*step_fun(xmin,x);

%constraint for upper bound of state constraints
b_up = @(x,xmax) k_cons*(x - xmax).^2*step_fun(x,xmax);

%assume we are only enforcing constraints on one of the velocity states for now
% cons_idx = [3, 4];

% assume we are enforcing constraints on all states
cons_idx = [1, 2, 3, 4];

b = 0;
for ii = 1:length(cons_idx)
    % if xmax_s(cons_idx(ii)) ~= inf
    b = b + b_low(x_s(cons_idx(ii)), - xmax_s(cons_idx(ii)));
    b = b + b_up(x_s(cons_idx(ii)), xmax_s(cons_idx(ii)));
    % end
end

L = (xd_s-Fd).'*G*(xd_s-Fd);
L_cons  = L + b;

%get necessary constraint function derivatives
% g1 = - xmax_s(cons_idx(ii)) - x_s(cons_idx(ii));
% g2 = x_s(cons_idx(ii)) - xmax_s(cons_idx(ii));
% dg1_dx = jacobian(g1,x_s).';
% dg2_dx = jacobian(g2,x_s).';
% 
% db_i = @(g,dg_dx) 0.5*k_cons*g*dg_dx*( 2 + 2*tanh(k_step*g) + k_step*g*(sech(k_step*g))^2);
% 
% 
db_dx_sym = jacobian(b,x_s).';
% db_dx_ana = db_i(g1,dg1_dx) + db_i(g2,dg2_dx);
% 
% %verify that analytical expression matches symbolic one
% simplify(db_dx_sym - db_dx_ana);


%% Building symbolic Ginv*d/dt(dL_barr/dxd)
pL_cons_pxd = jacobian(L_cons, xd_s).';
% replace the vars with in pL_pxd since we will be taking a d/dt of it
pL_cons_pxd_f = subs(pL_cons_pxd, [x_s; xd_s], [X_t; Xd_t]);
dt_pL_cons_pxd_f = simplify(diff(pL_cons_pxd_f,t)); % derivative with respect to time


% replace back with the symbols that corresponds to the diff(.)
dt_pL_cons_pxd = subs(dt_pL_cons_pxd_f, diff_vars, new_vars );
%TODO modify G_inv to be identity here
G_inv = inv(G);
% p1 = simplify(G_inv*dt_pL_barr_pxd,'Steps',100)
p1_v2 = (G_inv*dt_pL_cons_pxd);


%% Building analytic Ginv*d/dt(dL_barr/dxd)

pL_pxd = jacobian(L,xd_s).';
% 
Ginv_pL_pxd = G_inv * pL_pxd;
% replace the vars with in pL_pxd since we will be taking a d/dt of it
pL_pxd_f = subs(pL_pxd, [x_s; xd_s], [X_t; Xd_t]);
dt_pL_pxd_f = simplify(diff(pL_pxd_f,t)); % derivative with respect to time
% replace back with the symbols that corresponds to the diff(.)
dt_pL_pxd = subs(dt_pL_pxd_f, diff_vars, new_vars );
% 
Ginv_dt_pL_pxd = G_inv*dt_pL_pxd;
% 
p1_ana = Ginv_dt_pL_pxd;
% 
simplify((p1_v2-p1_ana),'Steps',1)

%% Building symbolic Ginv*(dL_barr/dx)

pL_cons_px = jacobian(L_cons, x_s).';

% p2 = simplify(G_inv*pL_barr_px,'Steps',100)
p2_v2 = (G_inv*pL_cons_px);

%% Building analytic Ginv*(dL_barr/dx)

% pL_px = jacobian(L,x_s).';
% pL_cons_px_ana = pL_px + db_dx_ana;
% p2_ana = G_inv * pL_cons_px_ana;
% simplify((p2_v2-p2_ana),'Steps',1)

%% Building partial symbolic Ginv * (dL_barr/dx)
% Ginv * (dL_barr/dx) = Ginv * (dL/dx) + Ginv(db/dx)
pL_px = jacobian(L, x_s).';
dL_barr_dx_part_sym = G_inv * pL_px + G_inv * db_dx_sym;
simplify(p2_v2 - dL_barr_dx_part_sym)
%% Do final constrained AGHF analytical vs symbolic
NMT_sym = p1_v2 - p2_v2;
% NMT_ana = p1_ana - p2_ana;
% 
% simplify((NMT_sym-NMT_ana),'Steps',1);

%% generate db dx
fp_db_dx = "sym_generated/get_db_dx_state_cons.m";
db_dx = jacobian(b, x_s).';
matlabFunction(db_dx, "File", fp_db_dx, "Vars", {k_cons, x_s(1), x_s(2), x_s(3), x_s(4), xmax_s});

%% NMT all symbolic by parts
nmt_sym_parts = p1_v2.' -  (G_inv * pL_px).' - db_dx;
%% Generate and store the symbolic function of the RHS

% store G_inv_d_dt_dL_dxd from the symbolic expression
% p1_v2 = (G_inv*dt_pL_cons_pxd);
fp_G_inv_d_dt_dL_dxd = "sym_generated/get_G_inv_d_dt_dL_dxd.m";
matlabFunction(p1_v2.', "Vars", {x_s(1), x_s(2), x_s(3), x_s(4), xd_s(1), ...
    xd_s(2), xd_s(3), xd_s(4),...
    xdd_s(1),xdd_s(2),xdd_s(3),xdd_s(4)}, "File", fp_G_inv_d_dt_dL_dxd);

% store G_inv_dL_dx
G_inv_dL_dx = G_inv * pL_px;
fp_G_inv_dL_dx = "sym_generated/get_G_inv_dL_dx.m";
matlabFunction(G_inv_dL_dx, "Vars", {k, x_s(1), x_s(2), x_s(3), x_s(4), xd_s(1), ...
    xd_s(2), xd_s(3), xd_s(4)}, "File", fp_G_inv_dL_dx);


% the c from my math notes is k_step here, equal to 50
fp_nmt_single_vel_cons = "sym_generated/get_nmt_single_vel_cons.m";
matlabFunction(NMT_sym.', "Vars", {k, k_cons, x_s(1), x_s(2), x_s(3), x_s(4), xd_s(1), ...
    xd_s(2), xd_s(3), xd_s(4),...
    xdd_s(1),xdd_s(2),xdd_s(3),xdd_s(4), xmax_s}, "File", fp_nmt_single_vel_cons);

for ii = 1 : num_tests
    RHS_eval = AGHF_RHS_func(test_k(ii), test_X(:, ii), test_Xd(:, ii), test_Xdd(:, ii));
    AGHF_RHS_res(:, ii) = RHS_eval;
end


















































