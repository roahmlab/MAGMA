
close all; clear; clc;

%add paths with symbolic fucntions for 2 link dynamics and extracted terms
%of the AGHF to verify correctness
addpath('../../../aghf_c/urdf_aghf/n_link/sym_generated')
addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../spectral/verify_N_pinnochio')

urdf_filename = 'dpend_v6.urdf';
% urdf_filename = 'kinova.urdf';

% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

%extract model info to pass to get_N
NB = model.NB;
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

%generate random data
Nt = 100;
x = rand(2*NB, Nt);
xd = rand(2*NB, Nt);
xdd = rand(2*NB, Nt);
tau = zeros(NB, Nt);
k = 10000;
G = blkdiag(k*eye(NB),eye(NB));

tic
L_pino = get_L_mex(urdf_filename, x(1:NB,:), x(NB+1:2*NB,:), xd(1:NB,:), xd(NB+1:2*NB,:), k);
toc

NM = get_NM_pino(urdf_filename, x, xd, xdd, k, NB, jtype, Xtree, parent, I, transmissionInertia);

save('/home/cesarramos/repos/AGHF/pseudo_spectral/python/src/validating_code/L_NM_pino.mat', ...
    "L_pino", "NM", "x", "xd", "xdd", "k")