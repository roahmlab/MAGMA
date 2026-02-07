close all; clc; clear;

% constants
% FP_BASE = "/home/cesarramos/repos/AGHF"; % change this in the server
FP_BASE = "/home/cesarramos/repos/AGHF";
FOLDER_CKP = "ckp/4link_batch_pino_v1";
N_PROCESSES = 9
NAME_RUN = "pino"

smax_list = [10, 100, 200]; % 3
lambda_list = [50000, 200000, 1000000]; % 3

NB = 4;
Nact = 4;
T = 1.0;

Y0 = [pi/2 0 0 0 zeros(1, NB + Nact)]'; %initial value
Yf = [pi/2 0.0 0.0 pi/4 zeros(1, NB + Nact)]'; % final value
N = 200;
Ns = 200;
tol_pde = 1e-2;


urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/4link_pend_v1.urdf"; 
% create the Matlab model in Roy Featherstone format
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

parpool('Processes', N_PROCESSES);
parfor ii = 1 : length(flattened_args)
    smax = flattened_args(ii).smax;
    lambda = flattened_args(ii).lambda;
    aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, @pde_ic);
    aghf.init_analytic_pino(convertStringsToChars(urdf_filename));
    res = aghf.get_res("analytic_pino");
    fn_ckp = NAME_RUN + "_smax=" + string(smax) + "_lambda=" + string(lambda) + ".mat";
    fp_ckp = FOLDER_CKP + "/" + fn_ckp;
    parsave(fp_ckp, res);
end

function parsave(fp, x)
    save(fp, "x");
end

function xt_0 = pde_ic(t, X0, Xf, T)
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(5) = X0(5) + sin(pi*(t/T));
    xt_0(6) = X0(6) + sin(pi*(t/T));
    xt_0(7) = X0(7) + sin(pi*(t/T)); 
    xt_0(8) = X0(8) + sin(pi*(t/T));
end