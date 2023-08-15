% We compare our implementations of AGHF for the double pendulum.
% The implementations are:
% - AGHF state augmented 
% - AGHF G_i
clear all; close all; clc;
%% First the AGHF state augmented
clear all; close all; clc;
FP_BASE = '/home/cesarramos/repos/AGHF';
NB = 2;
Nact = 2;
T = 1.0;
Y0 = [pi/2 0 0 0 0 0]'; %initial value
Yf = [0 -pi/2 0 0 0 0]'; %final value
% Yf = [0 0 0 0 0 0]'; %final value
Nt = 20;
Ns = 50;
% Nt = 200;
% Ns = 200;
mass = 1;
l = 1;

tol_pde = 1e-2;

folder_sym = 'sym_generated';
mass_fn = 'D_2link_Ac_sg';
cor_fn = 'C_2link_Ac_sg';   
gravity_fn = 'G_2link_Ac_sg';
partial_lagr_fn = 'dL_dy_2link_arm_sg';
sel_mode = "symbolic";
% smax = 100;
% k = 500000;
smax = 0.05;
k = 1000;
%
aghf = aghf_method(NB, Nact, T, Y0, Yf, Nt, Ns, smax, k, tol_pde, @pde_ic_ext);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
tic;
profile on
res = aghf.get_res(sel_mode);   
profile off
toc

% plotting
f_plot = makefuns_plot();
[Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = aghf.get_result_Y(res.sol);
% [Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] =  aghf.get_result_Y_indexed(res.sol, end);
X_sol = X_sol.';
[t, X_ode] = aghf.get_fwd_dyn(sel_mode, Y_sol);

f_plot.plot_trajectory(Y_sol, X_ode, [], [], 1, 1, res, []);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 2, 2, res, []);

%% The AGHF G_i method

clear all; close all; clc;
FP_BASE = '/home/cesarramos/repos/AGHF';
NB = 2;
Nact = 2;
T = 1.0;
Y0 = [pi/2 0 0 0 0 0]'; %initial value
Yf = [0 -pi/2 0 0 0 0]'; %final value
% Yf = [0 0 0 0 0 0]'; %final value
% Nt = 20;
% Ns = 50;
Nt = 100;
Ns = 50;
mass = 1;
l = 1;

tol_pde = 1e-2;

folder_sym = 'sym_generated';
mass_fn = 'D_2link_Ac_sg';
cor_fn = 'C_2link_Ac_sg';   
gravity_fn = 'G_2link_Ac_sg';
partial_lagr_fn = 'dL_dy_2link_arm_sg';
sel_mode = "symbolic";
smax = 0.05;
k = 1000;
% smax = 100;
% k = 500000;

X0 = Y0(1 : 2 * NB);
Xf = Yf(1 : 2 * NB);
pL_px_fn = 'dL_dx_2link_arm_sg_G_i';
pL_pxd_fn = 'dL_dxd_2link_arm_sg_G_i';
aghf_G_i = aghf_method(NB, Nact, T, X0, Xf, Nt, Ns, smax, k, tol_pde, @pde_ic_G_i, "G_i");
aghf_G_i.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
aghf_G_i.init_symb_G_i(pL_px_fn, pL_pxd_fn);
profile on
res_G_i = aghf_G_i.get_res(sel_mode); 
profile off
res_G_i.elapsed_time
% plotting
f_plot = makefuns_plot();
intgrids = 10000;
[Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol, U_full, bufull, tnew] = aghf_G_i.get_result_Y(res_G_i.sol, intgrids);
%
% [Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] =  aghf.get_result_Y_indexed(res.sol, end);
% X_sol = X_sol.';
[t, X_ode] = aghf_G_i.get_fwd_dyn_G_i(sel_mode, bufull, tnew);

f_plot.plot_trajectory(Y_sol, X_ode, [], [], 1, 1, res_G_i, []);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 2, 2, res_G_i, []);
%% helper functions
function xt_0 = pde_ic_ext(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(5) = X0(5) + sin(pi*(t/T));
    xt_0(6) = X0(6) + sin(pi*(t/T));
    
end

function xt_0 = pde_ic_G_i(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    % xt_0(3) = X0(3) + sin(pi*(t/T));
    % xt_0(4) = X0(4) + sin(pi*(t/T));
    
end