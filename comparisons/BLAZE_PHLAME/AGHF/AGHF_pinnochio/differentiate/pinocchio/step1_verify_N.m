% Example script for getting the N for the AGHF

%% Load in URDF and other info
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

% choose Nt random configurations
Nt = 1;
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

%% Compare symbolic N to Pinnochio N

%Call get_N to get N from Pinnochio
[N,N_Ginv_d_dt_dL_dxd, N_p2p3p4_pino] = get_N_pino(urdf_filename, q, qd, qdd, qddd,NB, jtype, Xtree, parent, I, transmissionInertia);


%Compute N from symbolic functions
i=1;
N_p2p3p4_sym = N_p2p3p4_func(q(1,i), q(2,i), qd(1,i), qd(2,i), ...
    qdd(1,i), qdd(2,i), qddd(1,i), qddd(2,i));

N_Ginv_d_dt_dL_dxd_sym = N_Ginv_d_dt_dL_dxd_func(q(1,i), q(2,i), qd(1,i), qd(2,i), ...
    qdd(1,i), qdd(2,i), qddd(1,i), qddd(2,i));


error_N_p2p3p4 = abs(N_p2p3p4_pino - N_p2p3p4_sym')
error_N_Ginv_d_dt_dL_dxd = abs(N_Ginv_d_dt_dL_dxd-N_Ginv_d_dt_dL_dxd_sym')


