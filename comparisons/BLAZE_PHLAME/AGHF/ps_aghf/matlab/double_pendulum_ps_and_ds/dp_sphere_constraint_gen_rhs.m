% we generate the RHS using the symbolic expression from matlab for a
% double pendulum with a single obstacle. We want both rhs that activate
% the barrier function and others that do not.

%%
clear all;
clc;
close all;

%% paths
addpath("cheb_helper_functions/");
addpath("double_pendulum_dynamics/");
addpath("../sym_generated/");

%% Parameters for the double pendulum
g_v = 9.81; % gravity
l_v = 1.0; % length of the pendulum
m_v = 1.0; % mass of the pendulum
NB = 2; % number of bodies, 2 since we have two links in the double pendulum
Nact = 2; 
x0 = [-pi/2; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [pi/2; 0; 0; 0];
s_span = [0 100];
K = 1e6; %% this is the penalty term to ensure that x and xdot are related to one another
k_cons = K;
output = 0; %% if this is 1 then we output the value of the action functional and dx/ds at each step
% obs_mat_values = [1.75; 0.75; 0; 0.5];
% obs_mat_values = [1e3; 1e3; 0; 0.01];
% obs_mat_values = [-0.139495; 0.0; 1.18; 0.2];
obs_mat_values = [-0.0736272; 0.0; 1.44766; 0.1];

N = 11; % degree of the polynomial
abs_tol = 1e-10; % for the integration
rel_tol = 1e-10; % for the integration

%% compute the chebyshev nodes, differentiation matrix, truncated moments, and cheb poly evaluation on chebnodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative

%% helper functions for plotting and evaluating actional functional in chebyshev basis
syms r % time
syms c [N, 1] %
dt = 1e-2;
t = (-1:dt:1)';
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT(0:N, r));
q_mat = apply_func_to_vector(q, t);

%% Generate the initial condition
init_ps(:,1) = linspace(xf(1),x0(1),N+1);
init_ps(:,2) = linspace(xf(2),x0(2),N+1);
init_ps(2:end-1,2) = pi/2;
init_dps = D * init_ps; %% computing the derivative of the initial condition
init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; %% now we've arranged it so that init_aps = [ q1 q2 q1_dot q2_dot ] without the initial conditions
init_aps = init_aps(:);

aps_helper_init = reshape( init_aps, N-1, NB * 2 );
x_init = [ xf'; aps_helper_init; x0' ];

%% Solve the AGHF system without the obstacle formulation so that we a solution trajectory that is in collision
if(output)
    options = odeset('AbsTol', abs_tol, 'RelTol', rel_tol, 'OutputFcn', ...
        @(s,aps,flag) outputaghf_sphere(s, aps, flag, q, D, D2, K, x0, xf, N, NB, chebnodes, obs_mat_values, k_cons) );
else
    options = odeset('AbsTol', abs_tol, 'RelTol', rel_tol );
end


tic;
[ tau, sol ] = ode15s(@(s, aps) aghf_sphere_cons(s, aps, D, D2, K, ...
    k_cons, x0, xf, N, NB, obs_mat_values), s_span, init_aps(:), options );
t_solve = toc;

% solve without the obstacles so we can make sure that the AGHF is actually
% doing something
no_obs_mat = [1e3; 1e3; 1e3; 1e-2];
[ tau_no, sol_no ] = ode15s(@(s, aps) aghf_sphere_cons(s, aps, D, D2, K, ...
    k_cons, x0, xf, N, NB, no_obs_mat ), s_span, init_aps(:), odeset('AbsTol', abs_tol, 'RelTol', rel_tol ) );

%% Plot the solution that is in collision
aps_no_obs = sol_no(end, :).';
aps_helper_no = reshape( aps_no_obs, N-1, NB * 2 );
x_no = [ xf'; aps_helper_no; x0'];

% plot the end effector position at end of solution
figure;
label_ini = "initial trajectory with obstacle";
plot_end_effector_traj(x_init, q_mat, obs_mat_values, label_ini);
label_no_obs = "no obstacles soln";
plot_end_effector_traj(x_no, q_mat, no_obs_mat, label_no_obs);


%% Computing the rhs(more than one)

% n_extra_cases = 1000;

aps_collision = sol_no(end, :).';
rhs = aghf_sphere_cons(0, aps_collision, D, D2, K, k_cons, x0, xf, N, NB, obs_mat_values);
rhs_res = reshape(rhs, N-1, NB * 2).';
c_cons = 50;
[x, dx, ddx] = aps_to_x_dx_ddx(aps_collision, N, NB, xf, x0, D, D2);

%% add extra test cases
min_val = -4;
max_val = 4;
n_extra_cases = 1e3;


rhs_res_extra = zeros(2*NB, n_extra_cases);
x_extra_sto = rand(n_extra_cases, 2*NB) * 2 * pi;
xd_extra_sto = (max_val - min_val) .* rand(n_extra_cases, 2*NB) + min_val;
xdd_extra_sto = 2.*(max_val - min_val) .* rand(n_extra_cases, 2*NB) + 2*min_val;    

for ii = 1 : n_extra_cases
    x_extra = x_extra_sto(ii, :);
    xd_extra = xd_extra_sto(ii, :);
    xdd_extra = xdd_extra_sto(ii, :);

    rhs_res_extra(:, ii) = get_nmt_sphere_cons(K, k_cons, x_extra(:,1), x_extra(:,2), x_extra(:,3), x_extra(:,4), ...
        xd_extra(:,1), xd_extra(:,2), xd_extra(:,3), xd_extra(:,4),...
        xdd_extra(:,1), xdd_extra(:,2), xdd_extra(:,3), xdd_extra(:,4),  obs_mat_values);

end

%% store rhs and data to run later test
fp_data = "../../psaghf/tests/matlab_files/data_double_pendulum_aug_aghf_sphere_constraints_rhs.mat";
num_tests = size(x, 1)- 2 + n_extra_cases;
test_X = x.';
test_Xd = dx.';
test_Xdd = ddx.';

test_X = test_X(:, 2 : end - 1);
test_Xd = test_Xd(:, 2 : end - 1);
test_Xdd = test_Xdd(:, 2 : end - 1);

test_X = [test_X, x_extra_sto.'];
test_Xd = [test_Xd, xd_extra_sto.'];
test_Xdd = [test_Xdd, xdd_extra_sto.'];


test_k = ones(num_tests + n_extra_cases, 1) .* K;
test_k_cons = test_k;
c_cons = ones(num_tests + n_extra_cases, 1) .* c_cons;
single_obs_mat = obs_mat_values;

rhs_res = [rhs_res, rhs_res_extra];


save(fp_data, "num_tests", "test_X", "test_Xd", "test_Xdd", "test_k", "test_k_cons", "c_cons", "rhs_res", "single_obs_mat");


%% helper functions
function [x, dx, ddx] =  aps_to_x_dx_ddx(aps, N, NB, xf, x0, D, D2)

% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );

% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];
dx = D * x;
ddx = D2 * x;


end




















































