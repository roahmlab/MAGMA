% generate the AGHF dynamics for the double pendulum
% with a single obstacles
% constraints formulation b(x) = k_cons * (g(x)^2) * S(g(x))

close all;
clear all;
clc;

%%
addpath('sym_generated/');

%% Parameters of the dynamical system
NB = 2;
Nact = 2;
m_v = 1;
l_v = 1;
n_obstacles = 1;

%% Symbolic variables
q_s = sym('q_s', [NB, 1], 'real');
qd_s = sym('qd_s', [NB, 1], 'real');
qdd_s = sym('qdd_s', [NB, 1], 'real');
qddd_s = sym('qddd_s', [NB, 1], 'real');

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');
obs_mat_s = sym('obs_mat_s', [4, n_obstacles], 'real');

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

%% Build constraints penalty function

syms k_cons

k_step = 50; % called c in my math notes
c_cons = k_step;
step_fun = @(y) 0.5 + 0.5*tanh(k_step*y);


% Functions for the end effector
FK_func = @(x) [-(cos(x(1,:)) + cos(x(1,:)+x(2,:)));
                0 * x(1,:);
                sin(x(1,:)) + sin(x(1,:)+x(2,:))
                ];

dFK_dx_func = @(x) [ sin(x(2,:) + x(1,:)) + sin(x(1,:)), 0, cos(x(2,:) + x(1,:)) + cos(x(1,:)); 
                     sin(x(2,:) + x(1,:)), 0, cos(x(2,:) + x(1,:))];

% functions for the first joint(the base that is static)
FK_base_func = @(x) [ 0 * x(1,:);  0 * x(1,:);  0 * x(1,:)];
dFK_dx_base = @(x) [0* x(1,:), 0 * x(1,:), 0;
                    0*x(1,:), 0 * x(1,:), 0];

% functions for the second joint(connecting first and second link)
FK_second_func = @(x) [-cos(x(1,:)) ;
                        0 * x(1,:);
                        sin(x(1,:))
                        ];
dFK_dx_second = @(x) [
    sin(x(1, :)), 0, cos(x(1, :));
    0, 0, 0
    ];

% inequality constraint for obstacles
ineq_func = @(fk_val, c, R) R^2 - norm(fk_val - c)^2;

% obs_mat_s = sym('obs_mat_s', [4, n_obstacles], 'real');
b = 0;
for ii = 1 : n_obstacles
    curr_c = obs_mat_s(1 : 3, ii);
    curr_R = obs_mat_s(4, ii);
    % base joint
    ineq_val = ineq_func(FK_base_func(x_s), curr_c, curr_R);
    b_base_sym = k_cons * (ineq_val^2) * step_fun(ineq_val);
    b = b + b_base_sym;
    % second joint
    ineq_val = ineq_func(FK_second_func(x_s), curr_c, curr_R);
    b_sec_sym = k_cons * (ineq_val^2) * step_fun(ineq_val);
    b = b + b_sec_sym;
    % end effector
    % Removing the end effector from the computation because in c++
    % we only consider joint frames, thus, for the double pendulum there 
    % is no joint frame at the end effector.
    % ineq_val = ineq_func(FK_func(x_s), curr_c, curr_R);
    % b_3rd_sym = k_cons * (ineq_val^2) * step_fun(ineq_val);
    % b = b + b_3rd_sym;


end

%% Now we compute NMT
L = (xd_s-Fd).'*G*(xd_s-Fd);
L_cons  = L + b;
db_dx_sym = jacobian(b,x_s).';

%% Building symbolic Ginv*d/dt(dL_barr/dxd)
pL_cons_pxd = jacobian(L_cons, xd_s).';
% replace the vars with in pL_pxd since we will be taking a d/dt of it
pL_cons_pxd_f = subs(pL_cons_pxd, [x_s; xd_s], [X_t; Xd_t]);
dt_pL_cons_pxd_f = simplify(diff(pL_cons_pxd_f,t)); % derivative with respect to time


% replace back with the symbols that corresponds to the diff(.)
dt_pL_cons_pxd = subs(dt_pL_cons_pxd_f, diff_vars, new_vars );
G_inv = inv(G);
% p1 = simplify(G_inv*dt_pL_barr_pxd,'Steps',100)
G_inv_dt_pL_cons_pxd = (G_inv*dt_pL_cons_pxd);

%% Building symbolic Ginv*(dL_barr/dx)

pL_cons_px = jacobian(L_cons, x_s).';

% p2 = simplify(G_inv*pL_barr_px,'Steps',100)
G_inv_pL_cons_px = (G_inv*pL_cons_px);

%% Assemble NMT
NMT_sym = G_inv_dt_pL_cons_pxd - G_inv_pL_cons_px;


%% Store NMT symbolic

fp_nmt_sphere_cons = "sym_generated/get_nmt_sphere_cons.m";
fp_b_value_sphere_cons = "sym_generated/get_b_value_sphere_cons.m";
matlabFunction(NMT_sym.', "Vars", {k, k_cons, x_s(1), x_s(2), x_s(3), x_s(4), xd_s(1), ...
    xd_s(2), xd_s(3), xd_s(4),...
    xdd_s(1),xdd_s(2),xdd_s(3),xdd_s(4), ...
    obs_mat_s}, "File", fp_nmt_sphere_cons);

matlabFunction(b, "Vars", {k_cons, x_s(1), x_s(2), obs_mat_s}, "File", fp_b_value_sphere_cons);


%% Create values for testing
num_tests = 1e4;
c_cons = 50;

test_X = rand(num_tests, 2*NB);
test_Xd = rand(num_tests, 2*NB);
test_Xdd = rand(num_tests, 2*NB);
test_k = rand(1, num_tests) .* 1e5;

% The double pendulum moves on the XZ plane
single_obs_mat = rand(4, num_tests);
% single_obs_mat = [1; 0; 0; 10];
single_obs_mat(2, :) = 0;
single_obs_mat(4, :) = abs( single_obs_mat(4, :) * rand(1) * 10 );

rhs_res = zeros(2*NB, num_tests);

for ii = 1 : num_tests
    x = test_X(ii, :);
    dx = test_Xd(ii, :);
    ddx = test_Xdd(ii, :);
    k = test_k(1, ii);
    k_cons_val = k;
    obs_mat_val = single_obs_mat(:, ii);
    res = get_nmt_sphere_cons(k, k_cons_val, x(:,1), x(:,2), x(:,3), x(:,4), ...
        dx(:,1),dx(:,2),dx(:,3),dx(:,4),...
        ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4),  obs_mat_val);
    rhs_res(:, ii) = res;
end

fp_data = "../psaghf/tests/matlab_files/data_aghf_activated_obs_constraint.mat";
save(fp_data, "num_tests", "test_X", "test_Xd", "test_Xdd", "test_k", "rhs_res", "num_tests", ...
    "c_cons", "single_obs_mat");

% %% First joint(base)
% % vpa( double(subs(b_base_sym, [k_cons; obs_mat_s(:)], [k_cons_val; single_obs_mat(:)])))
% curr_c = single_obs_mat(1 : 3, 1);
% curr_R = single_obs_mat(4, 1);
% x_val = test_X(ii, :).';
% 
% FK_base_func(x_val)
% g_base = double(ineq_func(FK_base_func(x_val), curr_c, curr_R));
% g_base
% dg_dx_base = jacobian(ineq_func(FK_base_func(x_s), obs_mat_s(1:3), obs_mat_s(4)), x_s).';
% dg_dx_base
% S_base = step_fun(g_base);
% S_base
% 
% %% Second joint(connects first and second link)
% fk_second = FK_second_func(x_val);
% fk_second
% g_second = double(ineq_func(fk_second, curr_c, curr_R));
% g_second
% dg_dx_second_sym =  jacobian(ineq_func(FK_second_func(x_s), obs_mat_s(1:3), obs_mat_s(4)), x_s).';
% dg_dx_second = double( subs(dg_dx_second_sym, [x_s; obs_mat_s(:)], [x_val; single_obs_mat(:)]) );
% dg_dx_second
% S_second = step_fun(g_second);
% S_second
% g_second_sym = ineq_func(FK_second_func(x_s), obs_mat_s(1:3), obs_mat_s(4));
% b_second_sym = k_cons * g_second_sym^2 * step_fun(g_second_sym);
% db_second_dx_sym = jacobian(b_second_sym, x_s).';
% db_second_dx_num = double( subs(db_second_dx_sym, [k_cons; x_s; obs_mat_s(:)], [k_cons_val; x_val; single_obs_mat(:)]));
% db_second_dx_num
% 
% %% Third joint(end effecdtor)
% g_3rd_sym = ineq_func(FK_func(x_s), obs_mat_s(1:3), obs_mat_s(4));
% b_3rd_sym = k_cons * g_3rd_sym^2 * step_fun(g_3rd_sym);
% db_3rd_dx_sym = jacobian(b_3rd_sym, x_s).';
% db_3rd_dx_num = double( subs(db_3rd_dx_sym, [k_cons; x_s; obs_mat_s(:)], [k_cons_val; x_val; single_obs_mat(:)]));
% db_3rd_dx_num
% %% test values
% curr_c = single_obs_mat(1 : 3, 1);
% curr_R = single_obs_mat(4, 1);
% x_val = test_X(ii, 1);
% 
% db_base_dx_sym = jacobian(b_base_sym, x_s).';
% 
% ineq_val = ineq_func(FK_base_func(x_val), curr_c, curr_R)^2;
% b_val =  k_cons * (ineq_val) * step_fun(ineq_val);

%%










