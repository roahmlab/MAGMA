% similar to aghf_2link_batch, only that we will try more value combinations and use
% the faster symbolic code.

close all; clc; clear;

% constants
% FP_BASE = "/home/cesarramos/repos/AGHF"; % change this when running from the server
FP_BASE = "/home/cesarch/repos/AGHF";
FOLDER_CKP = "ckp/2link_batch_v2";

% parameters for the run
smax_list = [1, 10, 100, 200, 300, 400, 500, 1000, 2000, 5000, 10000]; % 11
lambda_list = [100, 200, 300, 400, 500, 1000, 5000, 50000, 100000, 200000, 1000000]; % 11

NB = 2;
Nact = 2;
T = 1.0;
Y0 = [pi/2 0 0 0 0 0]'; %initial value
Yf = [0 -pi/2 0 0 0 0]'; %final value
N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
mass = 1;
l = 1;
tol_pde = 1e-2;
folder_sym = 'sym_generated';
mass_fn = 'D_2link_Ac_sg';
cor_fn = 'C_2link_Ac_sg';   
gravity_fn = 'G_2link_Ac_sg';
partial_lagr_fn = 'dL_dy_2link_arm';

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

parpool('Processes', 60);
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