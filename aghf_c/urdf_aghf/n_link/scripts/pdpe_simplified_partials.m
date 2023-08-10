% We want to test a simpler implementation of pL_py that takes advantage of
% the fact that G is diagonal
% We will first run the test on a simple double pendulum.
% ( we would try a single pendulum but the analytic functions are not
% implemented for a single body system...)

close all; clc; clear;


s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

FP_BASE = "/home/cesarramos/repos/AGHF";
NB = 2;
Nact = 2;
T = 1.0;
Y0 = [pi/2 0 0 0 0 0]'; %initial value
Yf = [0 0 0 0 0 0]'; %final value
N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
mass = 1;
l = 1;
tol_pde = 1e-2;
smax = 10;
k = 500000;
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/dpend_v5.urdf";
model = create_model_from_urdf(urdf_filename);

aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, k, tol_pde, ...
    @pde_ic);
aghf.init_analytic(model)
res = aghf.get_res("analytic");

%% plotting

sel_mode = "analytic";
% plotting
f_plot = makefuns_plot();
[Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = aghf.get_result_Y(res.sol);
% [Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] =  aghf.get_result_Y_indexed(res.sol, end);
X_sol = X_sol.';
[t, X_ode] = aghf.get_fwd_dyn(sel_mode, Y_sol);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 1, 1, res, []);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 2, 2, res, []);



%% helper
function xt_0 = pde_ic(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(3) = X0(3) + sin(pi*(t/T));
    xt_0(4) = X0(4) + sin(pi*(t/T));
    
end