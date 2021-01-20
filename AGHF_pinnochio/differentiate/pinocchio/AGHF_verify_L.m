% Example script for getting the N for the AGHF

%% Load in URDF and other info
close all; clear; clc;

%add paths with symbolic fucntions for 2 link dynamics and extracted terms
%of the AGHF to verify correctness
addpath('../../../aghf_c/urdf_aghf/n_link/sym_generated')
addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../spectral/verify_N_pinnochio')
addpath('../../../new_spectral/')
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
k = 10;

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

%% L
x = [
    0.0104994319560711, ...
    0.141616734678351,...
    0.482809835482827,...
    0.580618433453006
].';

xd = [
    0.292988963991134,...
    0.438866965577127,...
    0.398265186954992,...
    0.137305480611584
].';

xdd = [
    0.952761708644887,...
    0.360044666230198,...
    0.836977407273554,...
    0.0413357256847293
].';
k = 10;
L_pino = get_L_mex(urdf_filename, x(1 : NB), x(NB+1: 2*NB), xd(1 : NB), xd(NB+1 : 2*NB), k)

i=1;
D_sym = D_2link_Ac_cm(1,1,x(1:NB,i));
C_sym = C_2link_Ac_cm(1, 1, x(1:NB,i), x(NB+1:2*NB,i));
g_sym = G_2link_Ac_cm(1, 1, x(1:NB,i));
D_inv_C_sym(:,i) = D_sym \ (- C_sym*x(NB+1:2*NB,i) - g_sym);
G = blkdiag(k*eye(NB),eye(NB));

F_d = [x(NB+1:2*NB); D_inv_C_sym];

L = (xd - F_d)' * G * (xd - F_d);

err = L-L_pino

%%
% x = rand(2*NB, Nt);
% xd = rand(2*NB, Nt);
% xdd = rand(2*NB, Nt);
% tau = zeros(NB, Nt);
% i = 1;
% k = 10000;
% G = blkdiag(k*eye(NB),eye(NB));
% 
% D_sym = D_2link_Ac_cm(1,1,x(1:NB,i));
% C_sym = C_2link_Ac_cm(1, 1, x(1:NB,i), x(NB+1:2*NB,i));
% g_sym = G_2link_Ac_cm(1, 1, x(1:NB,i));
% D_inv_C_sym(:,i) = D_sym \ (tau(:,i) - C_sym*x(NB+1:2*NB,i) - g_sym);
% 
% F_d = [x(NB+1:2*NB); D_inv_C_sym];
% 
% L = (xd - F_d)' * G * (xd - F_d);
% tic
% L_pino = get_L_mex(urdf_filename, x(1:NB,:), x(NB+1:2*NB,:), xd(1:NB,:), xd(NB+1:2*NB,:), k);
% toc
% [L_pino,xd_m_fd_pino,D_inv_C_pino] = get_L_mex(urdf_filename, x(1:NB,:), x(NB+1:2*NB,:), xd(1:NB,:), xd(NB+1:2*NB,:), k);
% 
% err = L-L_pino
