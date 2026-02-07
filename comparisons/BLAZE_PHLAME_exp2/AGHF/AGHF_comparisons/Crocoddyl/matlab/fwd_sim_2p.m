% Load result from python's crocoddyl
% Forward simulate

clear all;
close all;
clc;

addpath("matlab");
addpath(genpath('/home/cesarramos/repos/AGHF/AGHF_pinnochio'))

% Loading solution from crocoddyl
% res = load('storage/test_double_pendulum.mat');
res = load('storage/test_kinova.mat');

x0 = res.x0;
xf = res.xf;
weight_x = res.weight_x;
weight_u = res.weight_u;
weight_xf = res.weight_xf;
robot_name = res.robot_name;
dt = res.dt;
N = cast(res.N, "double");
X = res.X;
U = res.U;

% Values required to integrate
% t_int = [0, dt * N];
t_u = 0 : dt : dt*(N-1);
t_croco = 0 : dt : dt * N;
t_int = [0, dt * N];
%%
% urdf_filename = 'urdfs/dpend_v6.urdf';
urdf_filename = 'urdfs/kinova.urdf';

% Integrate
ode_func = @(tau, x) pino_dynamics(tau, x, U.', t_u, urdf_filename);
options_soln = odeset('RelTol', 1e-6, 'AbsTol', 1e-6);
[t_fwd, x_fwd] = ode45(ode_func, t_int, x0, options_soln);


%% 
figure;
plot(t_croco, X);
title('Soln croco');

figure;
plot(t_fwd, x_fwd);
title('Croco control used in forward simulation')
















