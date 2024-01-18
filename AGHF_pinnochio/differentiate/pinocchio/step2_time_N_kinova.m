% Example script for getting the N for the AGHF

%% Load in URDF and other info
close all; clear; clc;

%add paths with symbolic fucntions for 2 link dynamics and extracted terms
%of the AGHF to verify correctness
addpath('../../../aghf_c/urdf_aghf/n_link/sym_generated')
addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../spectral/verify_N_pinnochio')

% urdf_filename = 'dpend_v6.urdf';
urdf_filename = 'kinova.urdf';

% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% choose Nt random configurations
Nt = 11;
q = rand(model.NB, Nt);
qd = rand(model.NB, Nt);
qdd = rand(model.NB, Nt);
qddd = rand(model.NB, Nt);
tau = rand(model.NB, Nt);

%extract model info to pass to get_N
NB = model.NB;
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

%% Call get_N to get N from Pinnochio

iters = 10;
tic
for i = 1:iters
    tic
    [N,N_Ginv_d_dt_dL_dxd, N_p2p3p4_pino] = get_N_pino(urdf_filename, q, qd, qdd, qddd,NB, jtype, Xtree, parent, I, transmissionInertia);
    toc
end
toc

%% Time more accurately

f = @() get_N_pino(urdf_filename, q, qd, qdd, qddd,NB, jtype, Xtree, parent, I, transmissionInertia);
timeit(f)

fprintf('Official Timings')

f1 = @() getD_dot_crb_coder_mex(NB, jtype, Xtree, parent, I, transmissionInertia, q, qd);
timeit(f1)

f2 = @() differentiate_Hdot_mex(urdf_filename, q, qd);
timeit(f2)

