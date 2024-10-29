close all;
clear all;
clc;

%% Add paths
addpath("folder_sym/");

%% folders and stuff
folder_sym = "folder_sym";

%% 
use_out_fcn = true;
NB = 2;
% obstacles = [-1.9, 0.6, 0, 0.4;
%              0.29, -0.55, 0, 0.3;
%              ];


% obstacles = [-1.9, 0.6, 0, 0.4;
%              0.29, -0.55, 0, 0.3;
%              -0.77, 0.04, 0, 0.2;
%              -1.13, 1.43, 0, 0.4];

obstacles = [-1.9, 0.6, 0, 0.4];

% obstacles = [-1.9, 0.6, 0, 0.01];
n_obstacles = size(obstacles, 1);

k_ph1 = 0;
k_cons_ph1 = 1e2;
c_cons_ph1 = 100;
s_max_ph1 = 100;

k_ph2 = 1e3;
k_cons_ph2 = 2e3;
c_cons_ph2 = 1;
s_max_ph2 = 0.1;


% s_max = 1e4;
t_grids = 1e2;
s_grids = 2e2;
abs_tol = 1e-4;
rel_tol = 1e-4;
x0 = zeros(2*NB, 1);
x0(1) = -pi/2;
xf = zeros(2*NB, 1);
xf(1) = pi/2;
T = 1.0;
scaling = 1.0;
%% Generate the symbolic RHS
mass_fn = "D_" + string(NB) + "link_Ac_cm";
cor_fn = "C_" + string(NB) + "link_Ac_cm";
gravity_fn = "G_" + string(NB) + "link_Ac_cm";

% act_fn_ph1 = @(d, obs_rad) log(1 + 1/d^2);
% act_fn_ph2 = @(d, obs_rad) log(1 + 1/d^2);

% g_ph1 = @(obs_pos, fk_val, obs_rad) obs_rad^2 - (norm(obs_pos-fk_val))^2;
% g_ph2 = @(obs_pos, fk_val, obs_rad) obs_rad^2 - (norm(obs_pos-fk_val))^2;

g_ph1 = @(obs_pos, fk_val, obs_rad) obs_rad^2 - (norm(obs_pos-fk_val))^2;
g_ph2 = @(obs_pos, fk_val, obs_rad) obs_rad^2 - (norm(obs_pos-fk_val))^2;

act_fn_ph1 = @(g_val, c_cons) 0.5 + 0.5 .* tanh( c_cons * g_val );
% act_fn_ph1 = @(g_val, c_cons) 1;



% act_fn_ph2 = @(g_val, c_cons) 1;
act_fn_ph2 = @(g_val, c_cons) 0.5 + 0.5 .* tanh( c_cons * g_val );

barr_fn_ph1 = @(g_val, S_val, k_cons) k_cons .* g_val ^2 * S_val;
% barr_fn_ph1 = @(g_val, S_val, k_cons) k_cons .* exp(g_val) * S_val;

% barr_fn_ph1 = @(g_val, S_val, k_cons) k_cons .* ...
%               (1 / (1e-4 + g_val^2)) * S_val ;

% sigma_func = @(x) 1 ./ (1 + exp(-1 * x));
% b_func = @(x) exp(x) .* sigma_func(x);

% barr_fn_ph1 = @(g_val, S_val, k_cons) k_cons .* b_func(g_val);

barr_fn_ph2 = @(g_val, S_val, k_cons) k_cons .* g_val ^2 * S_val;

% barr_fn_ph2 = @(g_val, S_val, k_cons) k_cons .* ...
%               (1 / (1e-6 + g_val.^2)) * S_val ;

lam_icfun_ph1 = @(t) base_icfun(t, x0, xf, T);
% lam_icfun_ph2 is defined after phase 1 is solved.

fk_fn = @(x) [-(cos(x(1, :)) + cos(x(1, :) + x(2, :)));
                sin(x(1, :)) + sin(x(1, :) + x(2, :)); 
                0 * x(1, :)];

% Generate the symbolic ph1 lagrangian terms
[dL_dx_name_ph1, dL_dxd_name_ph1, L_ph1, b_ph1, g_max_ph1_fn] = ...
    sym_lagr_ph1(NB, ...
    folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn,...
    n_obstacles, g_ph1, act_fn_ph1, barr_fn_ph1);

% Generate the symbolic ph2 lagrangian terms
[dL_dx_name_ph2, dL_dxd_name_ph2, L_ph2, b_ph2, g_max_ph2_fn] = ...
    sym_lagr_ph2(NB, ...
    folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn, ...
    n_obstacles, g_ph2, act_fn_ph2, barr_fn_ph2);

%% Plot the FK of the initial trajectory to ph1

t_fk = linspace(0, T, t_grids);
q_mat = zeros(  NB, length( t_fk ) );
for ii = 1 : length(t_fk)
    curr_x = lam_icfun_ph1( t_fk( ii ) );
    q_mat(:, ii) = curr_x(1 : 2);
end
fk_ini = get_fk_traj(t_fk, q_mat, fk_fn);
make_fk_plot(fk_ini, obstacles, "Initial guess");

%% Solve phase 1
% act_fn_ph1
% g_ph1
% barr_fn_ph1

[res_ph1, t_solve_ph1, t_stack_ph1] = run_main_sym(k_ph1, x0, xf, T, ...
    s_max_ph1, t_grids, s_grids, abs_tol, rel_tol, NB, scaling, ...
    dL_dx_name_ph1, dL_dxd_name_ph1, ...
    obstacles, lam_icfun_ph1, k_cons_ph1, L_ph1, use_out_fcn, b_ph1, ...
    c_cons_ph1, g_max_ph1_fn, act_fn_ph1, g_ph1, barr_fn_ph1, fk_fn);

q_mat_sol = squeeze(res_ph1(end, :, 1 : 2)) .';
fk_sol = get_fk_traj(t_stack_ph1, q_mat_sol, fk_fn);
make_fk_plot(fk_sol, obstacles, "Solution of Phase 1")


%% Solve phase 2
% Xi_ph1 = squeeze( res_ph1(end, :, :) );
% 
% lam_icfun_ph2 = @(t) interp1(t_stack_ph1.', Xi_ph1, t).';
% [res_ph2, t_solve_ph2, t_stack_ph2] = run_main_sym(k_ph2, x0, xf, T, ...
%     s_max_ph2, t_grids, s_grids, abs_tol, rel_tol, NB, scaling, ...
%     dL_dx_name_ph2, dL_dxd_name_ph2, ...
%     obstacles, lam_icfun_ph2, k_cons_ph2, L_ph2, use_out_fcn, b_ph2, ...
%     c_cons_ph2, g_max_ph2_fn);
% 
% 
% q_mat_sol_ph2 = squeeze(res_ph2(end, :, 1 : 2)) .';
% fk_sol_ph2 = get_fk_traj(t_stack_ph2, q_mat_sol_ph2, fk_fn);
% make_fk_plot(fk_sol_ph2, obstacles, "Solution of Phase 2")
%% testing the coordinate system
% m = 1;
% l = 1;
% q0 = [-pi/2; 0];
% qd0 = [0; 0];

% rhs_fun = @(t, x) dyn_fun(mass_fn, cor_fn, gravity_fn, x, m, l);
% t_span = [0; 10];
% x0 = [q0; qd0];
% [t_sol, x_sol] = ode45(rhs_fun, t_span, x0);
