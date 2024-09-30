% we verify the NMT with barrier formulation analytical(computed with pinocchio)
% versus the same but obtained symbolically.
% we will do these verifications using the double pendulum

close all;
clear all;
clc;

%%
addpath('sym_generated/');
%% Parameters
n_obstacles = 1;
NB = 2;
%% Functions related to the barrier function

% building barrier function stuff(note, this was designed for a single obstacle)
% FK_func = @(x) [cos(x(1,:)) + cos(x(1,:)+x(2,:));
%         sin(x(1,:)) + sin(x(1,:)+x(2,:)); 
%         0 * x(1,:)];


% Functions for the end effector
% FK_func = @(x) [-(cos(x(1,:)) + cos(x(1,:)+x(2,:)));
%                 sin(x(1,:)) + sin(x(1,:)+x(2,:)); 
%                 0 * x(1,:)];

% Functions for the end effector
FK_func = @(x) [-(cos(x(1,:)) + cos(x(1,:)+x(2,:)));
                0 * x(1,:);
                sin(x(1,:)) + sin(x(1,:)+x(2,:))
                ];

% here x = [q1 q2]
% dFK_dx_func = @(x) [- sin(x(2,:) + x(1,:)) - sin(x(1,:)), cos(x(2,:) + x(1,:)) + cos(x(1,:)), 0; 
%             -sin(x(2,:) + x(1,:)), cos(x(2,:) + x(1,:)), 0];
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



%% make sure the distance aligns to c++
% vpa( norm(FK_base_func(x) - obstacle_position(1:3) )^2 )
% vpa( norm(FK_second_func(x) - obstacle_position(1:3) )^2 )
% vpa( norm(FK_func(x) - obstacle_position(1:3) )^2 )

%% Now we compute NMT_barr symbolically, designed for a single point in time
m_v = 1;
l_v = 1;

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');
obs_mat_s = sym('obs_mat_s', [4, n_obstacles], 'real');
syms k_s real;
syms t 'real';
syms tau_s real;

% Block to generate time derivatives of f(x(t)) symbolically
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

G_diag = blkdiag(diag(k_s*ones(NB,1)),diag(ones(NB,1)));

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
L = (xd_s-Fd).'*G*(xd_s-Fd);
G_inv = inv(G);

% Get symbolic things related to the obstacles for
multi_obstacle_barr_func_sym = generate_multi_obstacle_barr_func(@single_obs_barr_func, ...
    obs_mat_s, tau_s);

% add fk for all joints
fk_base_sym = FK_base_func(x_s(1:NB, :));
fk_second_joint_sym = FK_second_func(x_s(1:NB, :));

fk_end_eff_value_sym = FK_func(x_s(1:NB, :));

% dFK_dx_sym = dFK_dx_func(x_s(1:NB, :));
barr_value_base_s = multi_obstacle_barr_func_sym(fk_base_sym) - 1;
barr_value_second_s = multi_obstacle_barr_func_sym(fk_second_joint_sym) - 1;
barr_value_ef_s = multi_obstacle_barr_func_sym(fk_end_eff_value_sym) - 1;

barr_value_s  = 1 + barr_value_base_s + barr_value_second_s + barr_value_ef_s;

Lprime = barr_value_s * L;


%% get components of the RHS of the PDE with barrier

% Bulding d/dt (dLprime / dxd)
pLprime_pxd = jacobian(Lprime, xd_s).';
% replace the vars with in pL_pxd since we will be taking a d/dt of it
pLprime_pxd_f = subs(pLprime_pxd, [x_s; xd_s], [X_t; Xd_t]);
dt_pLprime_pxd_f = diff(pLprime_pxd_f,t); % derivative with respect to time
% replace back with the symbols that corresponds to the diff(.)
dt_pLprime_barr_pxd = subs(dt_pLprime_pxd_f, diff_vars, new_vars );
% Building dLprime / dx
pLprime_px = jacobian(Lprime, x_s).';

%% Get components of the RHS of the PDE without barrier

% Building d/dt (dL / dxd)
pL_pxd = jacobian(L, xd_s).';
pL_pxd_f = subs(pL_pxd, [x_s; xd_s], [X_t; Xd_t]);
dt_pL_pxd_f = diff(pL_pxd_f , t);
% replace back with the symbols that correspond to the diff(.)
dt_pL_pxd = subs(dt_pL_pxd_f, diff_vars, new_vars);
% building dL / dx
pL_px = jacobian(L, x_s).';

%% building NMT (or the RHS of the pde)
rhs_sym_barr = G_inv * (dt_pLprime_barr_pxd - pLprime_px);
rhs_sym = G_inv * (dt_pL_pxd - pL_px);

%% Generate the corresponding functions
rhs_barr_func = matlabFunction(rhs_sym_barr, "Vars", {k_s, tau_s, obs_mat_s, x_s, xd_s, xdd_s});
%% Evaluate for a bunch of values
rhs_func = matlabFunction(rhs_sym, "Vars", {k_s, x_s, xd_s, xdd_s});
%% Generate test cases without barrier
num_tests = 10000;
test_X = rand(2*NB, num_tests);
test_Xd = rand(2*NB, num_tests);
test_Xdd = rand(2*NB, num_tests);
test_k = rand(1, num_tests) .* 1e5;
rhs_res = zeros(2*NB, num_tests);

for ii = 1 : num_tests
    res = rhs_func(test_k(ii), test_X(:, ii), test_Xd(:, ii), test_Xdd(:, ii));
    rhs_res(:, ii) = res;
end

%% Generate test cases with barrier

num_tests_barr = 1000;
test_X_barr = rand(2*NB, num_tests_barr);
test_Xd_barr = rand(2*NB, num_tests_barr);
test_Xdd_barr = rand(2*NB, num_tests_barr);
test_k_barr = rand(1, num_tests_barr) .* 1e5;

% num_tests_barr = 1;
% test_k_barr = [74294.78292948398];
% test_X_barr = [0.62689932, 0.56397528, 0.53976186, 0.15935031].';
% test_Xd_barr = [ 0.87300132, 0.40314248, 0.30950234, 0.53687562].';
% test_Xdd_barr = [0.67287503, 0.63791307, 0.67436837, 0.01920381].';



tau = 1e-2;
rhs_res_barr = zeros(2*NB, num_tests_barr);

% single_obs_mat(3, :) = 0;
% single_obs_mat = [
%    0.05054609; 0.25884733; 0.0; 0.88599644
% ];

% The double pendulum moves on the XZ plane
single_obs_mat = rand(4, num_tests_barr);
single_obs_mat(2, :) = 0;

% single_obs_mat = [
%   0.06399078; 0.0; 0.96956706; 0.98325748
% ];

for ii = 1 : num_tests_barr
    res = rhs_barr_func(test_k_barr(ii), tau, single_obs_mat(:, ii), ...
        test_X_barr(:, ii), test_Xd_barr(:, ii), test_Xdd_barr(:, ii));
    rhs_res_barr(:, ii) = res;
end

%% BLock while debugging

% Continue here
% We found a simple case where the number don't match even with the
% rescaling
% norm(FK_func(test_X_barr) - single_obs_mat(1:3) ) ^ 2
% FK_base_func
% FK_second_func
%% Store results
fp_store = "../psaghf/tests/matlab_files/data_aghf_double_pendulum.mat";
save(fp_store, "num_tests", "test_X", "test_Xd", "test_Xdd", "test_k", "rhs_res", "num_tests_barr", ...
    "test_X_barr", "test_Xd_barr", "test_Xdd_barr", "test_k_barr", "tau", "rhs_res_barr", "single_obs_mat");


%% Debugging
% clc;
% vpa( norm( FK_base_func(test_X_barr) - single_obs_mat(1:3) ) ^ 2 )
% vpa( norm( FK_second_func(test_X_barr) - single_obs_mat(1:3) ) ^ 2 )
% vpa( norm( FK_func(test_X_barr) - single_obs_mat(1:3) ) ^ 2 )
% % barrier values
% b1 = vpa( single_obs_barr_func(FK_base_func(test_X_barr), single_obs_mat(4), tau, single_obs_mat(1:3)) - 1)
% b2 = vpa( single_obs_barr_func(FK_second_func(test_X_barr), single_obs_mat(4), tau, single_obs_mat(1:3)) - 1)
% b3 = vpa( single_obs_barr_func(FK_func(test_X_barr), single_obs_mat(4), tau, single_obs_mat(1:3)) - 1)
% 
% barr_total = b1 + b2 + b3 + 1 














