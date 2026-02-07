close all; clc; clear;

FP_BASE = "/home/cesarramos/repos/AGHF";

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
smax = 100;
lambda = 50000;
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/dpend_v6.urdf"; 
model = create_model_from_urdf(urdf_filename);
folder_sym = 'sym_generated';
mass_fn = 'D_2link_Ac_sg';
cor_fn = 'C_2link_Ac_sg';   
gravity_fn = 'G_2link_Ac_sg';
partial_lagr_fn = 'dL_dy_2link_arm';

%%
aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, @pde_ic);
aghf.init_analytic(model);
aghf.init_analytic_pino(convertStringsToChars(urdf_filename));
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);

%% 3: aghf gives the exact same result ?
res_pino = aghf.get_res("analytic_pino");
res_a = aghf.get_res("analytic");
res_s = aghf.get_res("symbolic");

%%
diff1 = norm(res_pino.sol(end, :, 1) - res_s.sol(end, :, 1));
diff2 = norm(res_pino.sol(end, :, 1) - res_a.sol(end, :, 1));

%% first: dynamics are the same
% [t_a, X_ode_a] = aghf.get_fwd_dyn_explicit_control("analytic");
% [t_p, X_ode_p] = aghf.get_fwd_dyn_explicit_control("analytic_pino");
% 
% figure(1);
% subplot(2, 1, 1);
% plot(t_a, X_ode_a(:, 1)); hold on;
% plot(t_p, X_ode_p(:, 1)); hold on;
% subplot(2, 1, 2);
% plot(t_a, X_ode_a(:, 2)); hold on;
% plot(t_p, X_ode_p(:, 2)); hold on;
% legend("Analytic old", "Pinocchio");

%% 2: the lagrangian is the same
q = rand([NB, 1]);
qd = rand([NB, 1]);
u = rand([Nact, 1]);

ud = rand([Nact, 1]);
y_dot = rand([2*NB + Nact, 1]);

[qdd, p_qdd_p_q, p_qdd_p_qd, p_qdd_p_tau] = differentiate_FDab_mex(aghf.urdf_fp, ...
                q, qd, u);
F_d = [qd; qdd; zeros(Nact, 1)];
pL_py_pino = aghf.get_pL_py_pino(p_qdd_p_q, p_qdd_p_qd, p_qdd_p_tau, F_d, y_dot);

% old analytic
[M, C, dM_dq, dC_dx] = differentiate_FDcrb(aghf.model, q, qd);
pL_py = aghf.get_pL_py_ein(M, C, dM_dq, dC_dx, aghf.NB, aghf.Nact, aghf.B, ...
                qd, qdd, u, ud, aghf.G, y_dot);

norm(pL_py_pino-pL_py)



%% helper function
function xt_0 = pde_ic(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(3) = X0(3) + sin(pi*(t/T));
    xt_0(4) = X0(4) + sin(pi*(t/T));
    
end





















