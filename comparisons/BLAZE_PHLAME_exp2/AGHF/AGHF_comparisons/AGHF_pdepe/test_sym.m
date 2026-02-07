% Symbolically compute the RHS.
% the G^{-1} outside the RHS will be assumed to be the identity.

close all; 
clear; 
clc;

%% adding paths
addpath('/home/cesarramos/repos/AGHF/aghf_c/urdf_aghf/n_link/sym_generated');
%% we load the symbolic functions
folder_sym = "/home/cesarramos/repos/AGHF/aghf_c/urdf_aghf/n_link/sym_generated";
NB = 2;
k = 1e5;
X0 = zeros(2*NB, 1);
Xf = zeros(2*NB, 1);
X0(1) = -pi/2;
Xf(1) = pi/2;
T = 2.0;
m = 0; % pdepe parameter
% dt = 1e-1;
s_max = 1e-2;
t_grids = 1e2;
s_grids = 1e3;

% t_stack = 0 : dt : T; % how fine will the finite difference be
t_stack = linspace(0, T, t_grids);
s_stack = [0 logspace(-6, log10(s_max), s_grids-1)];% just for recording
abs_tol = 1e-4;
rel_tol = 1e-4;
% opts_pdepe = odeset('RelTol', rel_tol, 'AbsTol', abs_tol);% affects ode15s inside pdepe

[sol, t_solve, t_stack] = run_main_sym(k, X0, Xf, T, s_max, ...
    t_grids, s_grids, abs_tol, rel_tol, NB);
fprintf("t_solve: %f \n", t_solve);

%%
% lam_pdefun = @(t, s, x, dxds) get_NMT_sym( t, s, x, dxds, dL_dx_func, dL_dxd_func, k);
% dL_dx_name = sprintf('dL_dx_%dlink_arm_cm', NB);
% dL_dxd_name = sprintf('dL_dxd_%dlink_arm_cm', NB);
% % dL_dx_path = fullfile(folder_sym, [dL_dx_name, '.m']);
% % dL_dxd_path = fullfile(folder_sym, [dL_dxd_name, '.m']);
% 
% % dL_dx_lam = str2func(string(dL_dx_path));
% % dL_dxd_lam = str2func(string(dL_dxd_path));
% 
% dL_dx_lam = str2func(string(dL_dx_name));
% dL_dxd_lam = str2func(string(dL_dxd_name));
% %%
% lam_pdefun = @(t, s, x, dxds) get_NMT_sym( t, s, x, dxds, dL_dx_lam, dL_dxd_lam, k, NB);
% 
% lam_icfun = @(t) base_icfun(t, X0, Xf, T);
% lam_bcfun = @(tl, xl, tr, xr, s) base_bcfun(tl, xl, tr, xr, s, X0, Xf);
% tic;
% sol = pdepe(m, lam_pdefun, lam_icfun, lam_bcfun, t_stack, s_stack, opts_pdepe);
% t_solve = toc;
% fprintf("t solve: %f\n", t_solve);

%% Extract solution
q_sol = squeeze( sol(end, :, 1 : NB) );
qd_sol = squeeze( sol(end, :, NB + 1 : 2 * NB) );

figure;
plot(t_stack, q_sol);

figure;
plot(t_stack, qd_sol);

