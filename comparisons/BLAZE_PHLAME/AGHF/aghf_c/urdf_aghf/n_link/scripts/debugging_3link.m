close all; clc; clear;

FP_BASE_CKP = "ckp/2link_batch_v2/";

fp = string(FP_BASE_CKP) + "/" + "symbolic_smax=100_lambda=1000";
loaded_struct = load(fp);
res = loaded_struct.x;

f_plot = makefuns_plot();
[Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = f_plot.get_result_Y(res);
% [t, X_ode] = aghf.get_fwd_dyn(obj, sel_mode, Y_sol)
% [t, X_ode] = aghf.get_fwd_dyn(sel_mode, Y_sol);

% f_plot.plot_trajectory(Y_sol, X_ode, [], [], 1, 1, res, []);
% f_plot.plot_trajectory(Y_sol, X_ode, [], [], 2, 2, res, []);
% f_plot.plot_trajectory(Y_sol, X_ode, [], [], 3, 3, res, []);
% f_plot.plot_trajectory(Y_sol, X_ode, [], [], 4, 4, res, []);

%%
