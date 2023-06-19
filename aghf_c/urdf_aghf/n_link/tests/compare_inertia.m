% compare inertia featherstone vs matlab code

close all; clc; clear;

FP_BASE = "/home/cesarramos/repos/AGHF";

% like importing a library
s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

NB = 3;
Nact = 3;
T = 1.0;
Y0 = [pi/2 0 pi/2 0 0 0 0 0 0]'; %initial value
Yf = [0 -pi/2 0 -pi/2 0 0 0 0 0]'; %final value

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

urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/triple_pend_v1.urdf"; 
% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

aghf = aghf_method(NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, @pde_ic);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
aghf.init_analytic(model);
%%

%%
% q = rand(aghf.NB, 1);
q = [0; 0; 0];
qd = rand(aghf.NB, 1);
[M, C, dM_dq, dC_dx] = differentiate_FDcrb(aghf.model, q, qd);
%%
robot = importrobot(urdf_filename);
smimport(urdf_filename);