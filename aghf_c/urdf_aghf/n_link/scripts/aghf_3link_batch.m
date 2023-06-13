close all; clc; clear;

% like importing a library
s_aghf = makefuns_aghf();
s_plot = makefuns_plot();


% constants
FP_BASE = "/home/cesarramos/repos/AGHF";
FOLDER_CKP = "ckp/3link_batch_v1";

% parameters for the run
smax_list = [0.1, 1, 10, 100, 500, 1000, 2000];

lambda_list = [500, 5000, 50000, 100000];



NB = 3;
Nact = 3;
T = 1.0;
Y0 = [pi/2 0 pi/2 0 0 0 0 0 0]'; %initial value
Yf = [0 -pi/2 0 -pi/2 0 0 0 0 0]'; %final value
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
% loading urdf model
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/triple_pend_v1.urdf";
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




function parsave(fp, x)
    save(fp, "x");
end

function xt_0 = pde_ic(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(4) = X0(4) + sin(pi*(t/T));
    xt_0(5) = X0(5) + sin(pi*(t/T));
    xt_0(6) = X0(6) + sin(pi*(t/T));
    
end







