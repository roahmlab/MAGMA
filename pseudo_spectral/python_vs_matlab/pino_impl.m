clear all;
% close all;
clc;
restoredefaultpath
addpath("cheb_helper_functions/");
addpath("double_pendulum_pinocchio/");
addpath("double_pendulum_pinocchio/double_pendulum_dynamics/");
addpath("aghf_fn/");
addpath("extract_controls/");
addpath("sym_dynamics_pendulum/");
addpath('/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/');
addpath(genpath('/home/cesarramos/repos/AGHF/AGHF_pinnochio/'));


NB = 2;


% ds = get_NM_pino(urdf_fn, x.', dx.', ddx.', K, NB, jtype, Xtree, parent, I, transmissionInertia);