% store in ckp/2link_batch_v1
% 24 cores -> use 20 at the same time

close all; clc; clear;

% like importing a library
s_aghf = makefuns_aghf();
s_plot = makefuns_plot();


% constants
FP_BASE = "/home/cesarramos/repos/AGHF";
FOLDER_CKP = "ckp/2link_batch_v1";

% parameters for the run
smax_list = [10, 100, 500, 1000, 2000];

lambda_list = [500, 5000, 50000, 100000];

% smax_list = [0.1];
% lambda_list = [500];

NB = 2;
Nact = 2;
T = 1.0;
Y0 = [pi/2 0 0 0 0 0]'; %initial value
Yf = [0 -pi/2 0 0 0 0]'; %final value
N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
mass = 1;
l = 1;
folder_sym = 'sym_generated';
tol_pde = 1e-2;
mass_fn = 'D_2link_Ac_sg';
cor_fn = 'C_2link_Ac_sg';   
gravity_fn = 'G_2link_Ac_sg';
partial_lagr_fn = 'dL_dy_2link_arm';

% loading urdf model
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/dpend_v5.urdf";
model = create_model_from_urdf(urdf_filename);

% main
flattened_args = [];
% flatten the double parfor
for ii = 1 : length(smax_list)
    for jj = 1 : length(lambda_list)
        idx = (ii - 1) * length(lambda_list) + jj;
        flattened_args(idx).smax = smax_list(ii);
        flattened_args(idx).lambda = lambda_list(jj);
    end
end

parpool('Processes', 10);
parfor ii = 1 : length(flattened_args)
    smax = flattened_args(ii).smax;
    lambda = flattened_args(ii).lambda;
    aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, @pde_ic);
    aghf.init_analytic(model);
    res_a = aghf.get_res("analytic");
    fn_ckp = "analytic_smax=" + string(smax) + "_lambda=" + string(lambda) + ".mat";
    fp_ckp = FOLDER_CKP + "/" + fn_ckp;
    parsave(fp_ckp, fp_ckp);
end

%%
% res_b = load(fp_ckp);
% res_b = res_b.res_a;
% 
% [Y_sol_a, Yd_sol_a, X_sol_a, Xd_sol_a, U_sol_a, Ud_sol_a] =...
%     aghf.get_result_Y(res_b.sol);
% [t_a, X_ode_a] = aghf.get_fwd_dyn("analytic", Y_sol_a);
% s_plot.plot_trajectory(Y_sol_a, X_ode_a, [], [], 1, 1, res_a, [])
% s_plot.plot_trajectory(Y_sol_a, X_ode_a, [], [], 2, 2, res_a, [])
%% helper
function xt_0 = pde_ic(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(3) = X0(3) + sin(pi*(t/T));
    xt_0(4) = X0(4) + sin(pi*(t/T));
    
end

% to respect matlab's "TRANSPARENCY"
function parsave(fp, x)
    save(fp, "x");
end