% We verify that the c++ implementation for NMT yields the same values for
% dx/ds as the mex implementation we have been using here for the double
% pendulum.

clear all;
close all;
clc;

addpath(genpath('/home/cesarramos/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio'));
addpath(genpath('../AGHF_pinnochio'));
addpath("cheb_helper_functions/");
addpath("aghf_fn/");
addpath("extract_controls/");
addpath('/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/');
addpath('../AGHF_comparisons/urdfs/');
addpath('../AGHF_pinnochio/differentiate/pinocchio');

rng(123)
N = 5;
NB = 2;
k = 100;
urdf_fn = 'dpend_v6.urdf';
% make sure this is global path
urdf_fn = which(urdf_fn);
% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_fn);
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

x = rand(1, N * 2*NB);
dx = rand(1, N * 2*NB);
ddx = rand(1, N * 2*NB);
x = reshape(x, 2*NB, N).';
dx = reshape(dx, 2*NB, N).';
ddx = reshape(ddx, 2*NB, N).';

[NMT] = get_NMT_pino(urdf_fn, x.', dx.', ddx.', k, NB, jtype, Xtree, parent, I, transmissionInertia);















