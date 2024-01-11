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
x = rand(2*model.NB, Nt);
xd = rand(2*model.NB, Nt);
xdd = rand(2*model.NB, Nt);
tau = rand(model.NB, Nt);
k = 10000;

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
M_expr = k*M_2p_cm(x(1,:)',x(2,:)',x(3,:)',x(4,:)',...
                   xd(1,:)',xd(2,:)',xd(3,:)',xd(4,:)',...
                   xdd(1,:)',xdd(2,:)',xdd(3,:)',xdd(4,:)',k);
N_expr = N_2p_cm(x(1,:)',x(2,:)',x(3,:)',x(4,:)',...
                   xd(1,:)',xd(2,:)',xd(3,:)',xd(4,:)',...
                   xdd(1,:)',xdd(2,:)',xdd(3,:)',xdd(4,:)',k);
Np1_expr = Np1_2p_cm(x(1,:)',x(2,:)',x(3,:)',x(4,:)',...
                   xd(1,:)',xd(2,:)',xd(3,:)',xd(4,:)',...
                   xdd(1,:)',xdd(2,:)',xdd(3,:)',xdd(4,:)',k);
Np2_expr = Np2_2p_cm(x(1,:)',x(2,:)',x(3,:)',x(4,:)',...
                   xd(1,:)',xd(2,:)',xd(3,:)',xd(4,:)',...
                   xdd(1,:)',xdd(2,:)',xdd(3,:)',xdd(4,:)',k);


N_Ginv_d_dt_dL_dxd_ces = Np1_expr(3:4);
%% Compare symbolic N to Pinnochio N
i=1;
%Call get_N to get N from Pinnochio
[N,N_Ginv_d_dt_dL_dxd, N_p2p3p4_pino, D_inv] = get_N_pino_NMversion(urdf_filename, x(1:NB,:), x(NB+1:2*NB,:),xd(1:NB,:), xd(NB+1:2*NB,:), xdd(NB+1:end,:),NB, jtype, Xtree, parent, I, transmissionInertia);

N_Ginv_d_dt_dL_dxd_sym = N_Ginv_d_dt_dL_dxd_func(x(1,i), x(2,i), x(3,i), x(4,i), ...
    xd(3,i), xd(4,i), xdd(3,i), xdd(4,i));

%% Compute M with pinnochio
i=1;
M = k*[zeros(NB,1);2*D_inv*D_inv*(xd(1:NB,i)-x(NB+1:2*NB,i))];
N = [2*(xdd(1:NB,i)-xd(NB+1:2*NB,i)); N];
NM_pino = (M+N)';

% %Compute N from symbolic functions
% i=1;
% N_p2p3p4_sym = N_p2p3p4_func(q(1,i), q(2,i), qd(1,i), qd(2,i), ...
%     qdd(1,i), qdd(2,i), qddd(1,i), qddd(2,i));
% 
% N_Ginv_d_dt_dL_dxd_sym = N_Ginv_d_dt_dL_dxd_func(q(1,i), q(2,i), qd(1,i), qd(2,i), ...
%     qdd(1,i), qdd(2,i), qddd(1,i), qddd(2,i));


% 
% error_N_p2p3p4 = abs(N_p2p3p4_pino - N_p2p3p4_sym')
% error_N_Ginv_d_dt_dL_dxd = abs(N_Ginv_d_dt_dL_dxd-N_Ginv_d_dt_dL_dxd_sym')




