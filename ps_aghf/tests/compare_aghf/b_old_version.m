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
G_diag = blkdiag(diag(k*ones(NB,1)),diag(zeros(NB,1)));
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

%% Do final constrained AGHF analytical vs symbolic
NMT_sym = b;
% NMT_ana = p1_ana - p2_ana;
% 
% simplify((NMT_sym-NMT_ana),'Steps',1);

%% Generate and store the symbolic function of the RHS

AGHF_RHS_func = matlabFunction(NMT_sym.', "Vars", {k_cons, x_s(1), x_s(2), x_s(3), x_s(4), xmax_s});

%% Generate test cases to unit test with
num_tests = 1000;
% test_X = rand(2*NB, num_tests);
test_X = 2 .* rand(2*NB, num_tests);
test_Xd = 2 .* rand(2*NB, num_tests);
test_Xdd = 2 .* rand(2*NB, num_tests);
test_k = rand(1, num_tests) .* 1e5;
test_k_cons = rand(1, num_tests) .* 1e5;
test_xmax = [1.0; 1.0; 1.0; 1.0];

c_cons = 50;
barrier_res = zeros(1, num_tests);

for ii = 1 : num_tests
    barrier_eval = AGHF_RHS_func(test_k_cons(ii), test_X(1, ii), test_X(2, ii), test_X(3, ii), test_X(4, ii), test_xmax);
    barrier_res(:, ii) = barrier_eval;
end

fp_data = 'data_dp_activated_state_constraints_barrier_phase1.mat';
save(fp_data, "num_tests", "test_X", "test_k_cons", "test_xmax", "c_cons", "barrier_res");
