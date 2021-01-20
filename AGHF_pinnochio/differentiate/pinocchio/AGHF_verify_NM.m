% Example script for getting the N for the AGHF

%% Load in URDF and other info
close all; clear; clc;

%add paths with symbolic fucntions for 2 link dynamics and extracted terms
%of the AGHF to verify correctness
addpath('../../../aghf_c/urdf_aghf/n_link/sym_generated')
addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../spectral/verify_N_pinnochio')
addpath(genpath('../../../new_spectral/'))
import aghf.sym_generated.*

urdf_filename = 'dpend_v6.urdf';
% urdf_filename = 'kinova.urdf';

% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% choose Nt random configurations
<<<<<<< Updated upstream
Nt = 1;
=======
Nt = 10;
>>>>>>> Stashed changes
x = rand(2*model.NB, Nt);
xd = rand(2*model.NB, Nt);
xdd = rand(2*model.NB, Nt);
tau = rand(model.NB, Nt);
<<<<<<< Updated upstream
k = 10;
=======
x_max = rand(2*model.NB, Nt);
k = 10000;
>>>>>>> Stashed changes

%extract model info to pass to get_N
NB = model.NB;
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

%% Check NM symbolically
NM_expr = NM_2p_cm(x(1,:)',x(2,:)',x(3,:)',x(4,:)',...
                   xd(1,:)',xd(2,:)',xd(3,:)',xd(4,:)',...
                   xdd(1,:)',xdd(2,:)',xdd(3,:)',xdd(4,:)',k);

%% Compare symbolic NM to Pinnochio NM
tic
NM = get_NM_pino(urdf_filename, x, xd, xdd, k, NB, jtype, Xtree, parent, I, transmissionInertia);
toc

err = NM-NM_expr';

%% Verify NM with barrier

NM_barr_sym = NM_2p_cm_barr(x,xd,xdd,x_max,k);

