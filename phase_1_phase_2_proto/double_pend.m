close all;
clear all;
clc;

%% Add paths
addpath("folder_sym/");

%% folders and stuff
folder_sym = "folder_sym";

%% 
NB = 2;
obstacles = [-1.5, 0.6, 0, 0.4];
n_obstacles = size(obstacles, 1);

k = 1e4;
k_cons = 1e4;
s_max = 1e-4;
t_grids = 1e1;
s_grids = 2e1;
abs_tol = 1e-4;
rel_tol = 1e-4;
x0 = zeros(2*NB, 1);
x0(1) = -pi/2;
xf = zeros(2*NB, 1);
xf(1) = pi/2;
T = 2.0;
scaling = 1.0;
%% Generate the symbolic RHS
mass_fn = "D_" + string(NB) + "link_Ac_cm";
cor_fn = "C_" + string(NB) + "link_Ac_cm";
gravity_fn = "G_" + string(NB) + "link_Ac_cm";

act_fn_ph1 = @(d, obs_rad) d^2;
act_fn_ph2 = @(d, obs_rad) log(1 + 1/d);

lam_icfun_ph1 = @(t) base_icfun(t, x0, xf, T);
% lam_icfun_ph2 = @(t) base_icfun(t, x0, xf, T);

fk_fn = @(x) [-(cos(x(1, :)) + cos(x(1, :) + x(2, :)));
                sin(x(1, :)) + sin(x(1, :) + x(2, :)); 
                0 * x(1, :)];

% Generate the symbolic ph1 lagrangian terms
[dL_dx_name_ph1, dL_dxd_name_ph1, L_ph1] = sym_lagr_ph1(NB, folder_sym, ...
    mass_fn, cor_fn, gravity_fn, fk_fn,...
    n_obstacles, act_fn_ph1);

% Generate the symbolic ph2 lagrangian terms
[dL_dx_name_ph2, dL_dxd_name_ph2, L_ph2] = sym_lagr_ph2(NB, folder_sym, ...
    mass_fn, cor_fn, gravity_fn, fk_fn, ...
    n_obstacles, act_fn_ph2);

%% Plot the FK of the initial trajectory to ph1

t_fk = 0 : 1e-1 : T;
q_mat = zeros(  NB, length( t_fk ) );
for ii = 1 : length(t_fk)
    curr_x = lam_icfun_ph1( t_fk( ii ) );
    q_mat(:, ii) = curr_x(1 : 2);
end
fk_ini = get_fk_traj(t_fk, q_mat, fk_fn);
make_fk_plot(fk_ini, obstacles);
%% Solve phase 1
use_out_fcn = false;
[res_ph1, t_solve_ph1, t_stack_ph1] = run_main_sym(k, x0, xf, T, ...
    s_max, t_grids, s_grids, abs_tol, rel_tol, NB, scaling, ...
    dL_dx_name_ph1, dL_dxd_name_ph1, ...
    obstacles, lam_icfun_ph1, k_cons, L_ph1, use_out_fcn);

q_mat_sol = squeeze(res_ph1(end, :, 1 : 2)) .';
fk_sol = get_fk_traj(t_stack_ph1, q_mat_sol, fk_fn);
make_fk_plot(fk_sol, obstacles)
%% testing the coordinate system
% m = 1;
% l = 1;
% q0 = [-pi/2; 0];
% qd0 = [0; 0];

% rhs_fun = @(t, x) dyn_fun(mass_fn, cor_fn, gravity_fn, x, m, l);
% t_span = [0; 10];
% x0 = [q0; qd0];
% [t_sol, x_sol] = ode45(rhs_fun, t_span, x0);
