close all; clc; clear;

% constants
% FP_BASE = "/home/cesarramos/repos/AGHF"; % change this in the server
FP_BASE = "/home/cesarch/repos/AGHF";
FOLDER_CKP = "ckp/3link_batch_v3";

% parameters for the run
smax_list = [1, 10, 100, 200, 300, 400, 500, 1000, 2000, 5000, 10000]; % 11
lambda_list = [100, 200, 300, 400, 500, 1000, 5000, 50000, 100000, 200000, 1000000]; % 11

NB = 3;
Nact = 3;
T = 1.0;
Y0 = [pi/2 0 pi/2 0 0 0 0 0 0]'; %initial value
Yf = [0 -pi/2 0 0.0 0 0 0 0 0]'; %final value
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

parpool('Processes', 40);
parfor ii = 1 : length(flattened_args)
    smax = flattened_args(ii).smax;
    lambda = flattened_args(ii).lambda;
    aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, @pde_ic);
    aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
    res = aghf.get_res("symbolic");
    fn_ckp = "symbolic_smax=" + string(smax) + "_lambda=" + string(lambda) + ".mat";
    fp_ckp = FOLDER_CKP + "/" + fn_ckp;
    parsave(fp_ckp, res);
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
