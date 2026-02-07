close all; clc; clear;

FP_BASE = "/home/cesarramos/repos/AGHF";

% like importing a library
s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

NB = 3;
Nact = 3;
T = 1.0;
Y0 = [pi/2 0 pi/2 0 0 0 0 0 0]'; %initial value
Yf = [0 -pi/2 0 -pi/2 0 0 0 0 0]'; %final value

% Y0 = [0 0 0 0 0 0]'; %initial value
% Yf = [0 -pi/2 0 0 0 0]'; %final value

N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
smax = 500;
% smax = 0.1;
lambda = 500000;
% lambda = 50;
mass = 1;
l = 1;
folder_sym = 'sym_generated';
tol_pde = 1e-2;
mass_fn = 'D_3link_Ac_sg';
cor_fn = 'C_3link_Ac_sg';   
gravity_fn = 'G_3link_Ac_sg';
partial_lagr_fn = 'dL_dy_3link_arm';

urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/triple_pend_v1.urdf"; 
% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, @pde_ic);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
aghf.init_analytic(model);

%%
% compare dynamics
% The dynamics (mass matrix and g ) are slightly different, but will ignore
% this for now...
% [t_a, X_ode_a] = aghf.get_fwd_dyn("analytic");
% [t_s, X_ode_s] = aghf.get_fwd_dyn("symbolic");
% 
% plot(t_a, X_ode_a(:, 1)); hold on;
% plot(t_s, X_ode_s(:, 1));
% 
% legend('analytic', 'symbolic');

%%
fprintf("Running analytic \n");
datetime(now,'ConvertFrom','datenum')
res_a = aghf.get_res("analytic");
fprintf("Took %d \n", res_a.elapsed_time)
datetime(now,'ConvertFrom','datenum')
[Y_sol_a, Yd_sol_a, X_sol_a, Xd_sol_a, U_sol_a, Ud_sol_a] =...
    aghf.get_result_Y(res_a.sol);

%%
[t_a, X_ode_a] = aghf.get_fwd_dyn("analytic", Y_sol_a);
%%
% s_plot.plot_trajectory(Y_sol_a, X_ode_a, [], [], 1, 1, res_a, [])
% s_plot.plot_trajectory(Y_sol_a, X_ode_a, [], [], 2, 2, res_a, [])

%% symbolic
fprintf("Running symbolic \n");
datetime(now,'ConvertFrom','datenum')
res_s = aghf.get_res("symbolic");
fprintf("Took %d \n", res_s.elapsed_time)
datetime(now,'ConvertFrom','datenum')
[Y_sol_s, Yd_sol_s, X_sol_s, Xd_sol_s, U_sol_s, Ud_sol_s] =...
    aghf.get_result_Y(res_s.sol);

%%
[t_s, X_ode_s] = aghf.get_fwd_dyn("symbolic", Y_sol_a);
% s_plot.plot_trajectory(Y_sol_s, X_ode_s, [], [], 1, 1, res_s, [])
% s_plot.plot_trajectory(Y_sol_s, X_ode_s, [], [], 2, 2, res_s, [])
%%
function xt_0 = pde_ic(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(3) = X0(3) + sin(pi*(t/T));
    xt_0(4) = X0(4) + sin(pi*(t/T));
    
end