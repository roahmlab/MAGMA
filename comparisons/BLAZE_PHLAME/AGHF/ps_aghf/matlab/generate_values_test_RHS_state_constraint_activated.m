clear all;
clc;
addpath("sym_generated/");
addpath("double_pendulum_ps_and_ds/")
%% Parameters
K = 1e5;
k_cons = K;
x_max = [50; 50; 2; 1.0];
% x0 = [-pi/2; 0; 0; 0]; % initial angle and velocity at t = -1
% xf = [pi/2; 0; 0; 0];
g_v = 9.81; % gravity
l_v = 1.0; % length of the pendulum
m_v = 1.0; % mass of the pendulum

Nact = 2;

N = 2; % number of bodies, 2 since we have two links in the double pendulum
p = 11; % degree of the polynomial
% x_max = [50; 50; 2.0; 1.0];

%% compute the chebyshev nodes, differentiation matrix, truncated moments, and cheb poly evaluation on chebnodes
% chebnodes = (cos( pi * (0:p)/p))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
% D = chebdiff(chebnodes,p); %% this is used to compute the first derivative
% D2 = D^2; %% use this to compute the second derivative

%% Create test cases
num_tests = 1e4;
test_X = rand(num_tests, 2*N);
test_Xd = rand(num_tests, 2*N);
test_Xdd = rand(num_tests, 2*N);
% test_X = rand(2*N, num_tests);
% test_Xd = rand(2*N, num_tests);
% test_Xdd = rand(2*N, num_tests);

test_k = rand(1, num_tests) .* 1e5;
test_x_max = abs( rand(2 * N, num_tests) );
rhs_res = zeros(2*N, num_tests);
c_cons = 50;

%%
for ii = 1 : num_tests
    x = test_X(ii, :);
    dx = test_Xd(ii, :);
    ddx = test_Xdd(ii, :);
    x_max = test_x_max(:, ii);
    k = test_k(1, ii);
    k_cons = k;
    res = get_nmt_single_vel_cons(k, k_cons, x(:,1), x(:,2), x(:,3), x(:,4), ...
        dx(:,1),dx(:,2),dx(:,3),dx(:,4),...
        ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4),  x_max);
    rhs_res(:, ii) = res;
     db_dx = get_db_dx_state_cons(k_cons, x(:,1), x(:,2), x(:,3), x(:,4), x_max).';

     G_inv_dL_dx = get_G_inv_dL_dx(k, x(:,1), x(:,2), x(:,3), x(:,4), ...
        dx(:,1),dx(:,2),dx(:,3),dx(:,4)).';

     G_inv_d_dt_dL_dxd = get_G_inv_d_dt_dL_dxd(x(:,1), x(:,2), x(:,3), x(:,4), ...
        dx(:,1),dx(:,2),dx(:,3),dx(:,4),...
        ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4));


end

fp_store = "../psaghf/tests/matlab_files/data_aghf_state_constraint_activated.mat";
save(fp_store, "num_tests", "test_X", "test_Xd", "test_Xdd", "test_k", "rhs_res", "num_tests", ...
    "c_cons", "test_x_max");

%%

%% Test db_dx
% for ii = 1 : num_tests
%     x = test_X(ii, :);
%     dx = test_Xd(ii, :);
%     ddx = test_Xdd(ii, :);
%     x_max = test_x_max(:, ii);
%     k = test_k(1, ii);
%     k_cons = k;
% 
% 
% end
% num_tests = 1e3;
% 
% 
% test_aps_flat = zeros( (p-1) * 2 * N, num_tests);
% test_rhs = zeros( (p-1) * 2 * N, num_tests);
% c_cons = 50;
% for ii = 1 : num_tests
%     init_ps = rand(p+1, N);
%     init_dps = D * init_ps;
%     init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ];
%     test_aps_flat(:, ii) = init_aps(:);
%     test_rhs(:, ii) = aghf_single_vel_cons(0, init_aps(:), D, D2, K, k_cons, x0, xf, p, N, x_max);
% end
% 
% fp_store = "../psaghf/tests/matlab_files/data_aghf_state_constraint_activated.mat";
% save(fp_store, "num_tests", "test_aps_flat", "test_rhs", "D", "D2", "K", "c_cons", "k_cons", ...
%     "x0", "xf", "p", "N", "x_max");





















