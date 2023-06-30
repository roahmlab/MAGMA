close all; clc; clear;

FP_BASE = "/home/cesarramos/repos/AGHF";

% like importing a library
s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

NB = 3;
Nact = 3;
T = 5.0;
Y0 = [pi/2 0 0.0 0 0 0 0 0 0]'; %initial value
Yf = [0 0.0 0 0.0 0 0 0 0 0]'; %final value

% Y0 = [0 0 0 0 0 0]'; %initial value
% Yf = [0 -pi/2 0 0 0 0]'; %final value

N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
smax = 500;
% smax = 0.1;
lambda = 500000;
% lambda = 50;
mass = 1;
l = 1;
folder_sym = 'sym_generated';
tol_pde = 1e-2;
mass_fn = 'D_3link_Ac_sg';
cor_fn = 'C_3link_Ac_sg';   
gravity_fn = 'G_3link_Ac_sg';
partial_lagr_fn = 'dL_dy_3link_arm';

urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/3link_pino_v1.urdf"; 
% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, @pde_ic);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
aghf.init_analytic(model);
aghf.init_analytic_pino(convertStringsToChars(urdf_filename));

%%
% compare dynamics
% The dynamics (mass matrix and g ) are slightly different, but will ignore
% this for now...
% [t_a, X_ode_a] = aghf.get_fwd_dyn("analytic");
% [t_s, X_ode_s] = aghf.get_fwd_dyn("symbolic");

U_sol = zeros(aghf.Nact, aghf.N);
U_sol(1, :) = sin(2*pi*aghf.tstack);

[t_a, X_ode_a] = aghf.get_fwd_dyn_explicit_control("analytic_pino", U_sol);
[t_s, X_ode_s] = aghf.get_fwd_dyn_explicit_control("analytic", U_sol);

%%
figure(1)
subplot(3, 1, 1);
plot(t_a, X_ode_a(:, 1)); 
hold on;
plot(t_s, X_ode_s(:, 1));
title("q1");

subplot(3, 1, 2);
plot(t_a, X_ode_a(:, 2)); 
hold on;
plot(t_s, X_ode_s(:, 2));
title("q2");

subplot(3, 1, 3);
plot(t_a, X_ode_a(:, 3)); 
hold on;
plot(t_s, X_ode_s(:, 3));
title("q3");


legend('analytic', 'symbolic');























