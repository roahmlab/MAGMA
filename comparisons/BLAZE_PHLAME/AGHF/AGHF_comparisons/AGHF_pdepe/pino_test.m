% loads a model from a urdf and solves the AGHF using pdepe
% designed for n-link pendulum
close all; 
clear; 
clc;

%add paths with symbolic fucntions for 2 link dynamics and extracted terms
%of the AGHF to verify correctness
addpath('../urdfs/pendulums')
addpath('/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs')
% urdf_filename = "dpend_v6.urdf";

% urdf_filename = 'dpend_v6.urdf';
% urdf_filename = 'kinova.urdf';
urdf_filename = "pen-2.urdf";

fp_urdf = which(urdf_filename);
model = create_model_from_urdf(urdf_filename);
NB = model.NB;
k = 1e5;
% X0 = [pi/2; 0; 0; 0];
% Xf = [-pi/2; 0; 0; 0];
X0 = zeros(2*NB, 1);
Xf = zeros(2*NB, 1);
X0(1) = -pi/2;
Xf(1) = pi/2;
T = 2.0;
m = 0; % pdepe parameter
% dt = 1e-1;

s_max = 1e-2;
t_grids = 1e2;
s_grids = 1e3;
abs_tol = 1e-4;
rel_tol = 1e-4;

[sol, t_solve, t_stack] = run_main_pino(k, X0, Xf, T, s_max, t_grids, s_grids, ...
    abs_tol, rel_tol, fp_urdf);
fprintf("t_solve: %f \n", t_solve);
%% Extract solution
q_sol = squeeze( sol(end, :, 1 : NB) );
qd_sol = squeeze( sol(end, :, NB + 1 : 2 * NB) );

figure;
plot(t_stack, q_sol);

figure;
plot(t_stack, qd_sol);




















































