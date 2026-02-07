close all; clc; clear;

s_plot = makefuns_plot();
% constants

% FP_BASE = "/home/cesarramos/repos/AGHF"; % change this in the server
FP_BASE = "/home/cesarch/repos/AGHF";
FOLDER_CKP = "ckp/3link_batch_v3";

NB = 3;
Nact = 3;
T = 1.0;
Y0 = [pi/2 0 0 0 0 0 0 0 0]'; %initial value
Yf = [0 0 pi/4 0.0 0 0 0 0 0]'; %final value
N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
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


% main
smax = 10;
lambda = 100;
aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, @pde_ic);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
aghf.init_analytic(model)
res = aghf.get_res("analytic");

%%
[Y_sol_s, Yd_sol_s, X_sol_s, Xd_sol_s, U_sol_s, Ud_sol_s] =...
    aghf.get_result_Y(res.sol);

[t_s, X_ode_s] = aghf.get_fwd_dyn("analytic", Y_sol_s);
s_plot.plot_trajectory(Y_sol_s, X_ode_s, [], [], 1, 1, res, []);
s_plot.plot_trajectory(Y_sol_s, X_ode_s, [], [], 2, 2, res, []);
s_plot.plot_trajectory(Y_sol_s, X_ode_s, [], [], 3, 3, res, []);


%%
function parsave(fp, x)
    save(fp, "x");
end

function xt_0 = pde_ic(t, X0, Xf, T)
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(4) = X0(4) + sin(pi*(t/T));
    xt_0(5) = X0(5) + sin(pi*(t/T));
    xt_0(6) = X0(6) + sin(pi*(t/T)); 
end
