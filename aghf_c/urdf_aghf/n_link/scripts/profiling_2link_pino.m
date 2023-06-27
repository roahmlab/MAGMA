close all; clc; clear;

% constants
FP_BASE = "/home/cesarramos/repos/AGHF";
smax = 100;
lambda = 50000;
NB = 2;
Nact = 2;
T = 1.0;
Y0 = [pi/2 0 0 0 0 0]'; %initial value
Yf = [0 -pi/2 0 0 0 0]'; %final value
N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
tol_pde = 1e-2;
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/dpend_v5.urdf"; 
model = create_model_from_urdf(urdf_filename);

aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, @pde_ic);
aghf.init_analytic_pino(convertStringsToChars(urdf_filename));
profile on
res = aghf.get_res("analytic_pino");
profile viewer

function xt_0 = pde_ic(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(3) = X0(3) + sin(pi*(t/T));
    xt_0(4) = X0(4) + sin(pi*(t/T));
    
end