close all; clear; clc;

%add paths with symbolic fucntions for 2 link dynamics and extracted terms
%of the AGHF to verify correctness
addpath('../../../aghf_c/urdf_aghf/n_link/sym_generated')
addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../spectral/verify_N_pinnochio')

urdf_filename = 'dpend_v6.urdf';

% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% choose N random configurations
Nt = 100;
q = rand(model.NB, Nt);
qd = rand(model.NB, Nt);
qdd = rand(model.NB, Nt);
qddd = rand(model.NB, Nt);
tau = rand(model.NB, Nt);

%% Compare mass and coriolis matrices to see if URDF model matches symbolic model
tic
[H_matlab,C_matlab] = HandC(model, q(:,1), qd(:,1))
toc

H_sym = D_2link_Ac_cm(1,1,q(:,1))
C_qd = C_2link_Ac_cm(1, 1, q(:,1), qd(:,1))*qd(:,1);
g = G_2link_Ac_cm(1, 1, q(:,1));
C_sym = C_qd+g

%% Get dD/dq and build D_dot manually

N = model.NB;
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,N);

tic
[H,dHdq] = getdHdq_crb_coder_mex_2pend(N, jtype, Xtree, parent, I, transmissionInertia, q(:,1), qd(:,1));
toc

D_dot_manual = zeros(model.NB,model.NB);
for i = 1:model.NB
    dHdq_q_i = dHdq(:,:,i)*qd(i,1);
    D_dot_manual = D_dot_manual + dHdq_q_i;

% %verifying that pinnochio is taking the tensor-vector 
% % product in the following way below
%     dHdq_q_i = dHdq(:,:,i)*qd;
%     D_dot_BZ(:,i) = dHdq_q_i;
end

%% Compute D_dot for mulitple qs in mex file and compare speed vs regular matlab

tic
[H,H_dot] = getD_dot_crb_coder_2pend(N, jtype, Xtree, parent, I, transmissionInertia, q, qd);
toc

tic
[H_mex,H_dot_mex] = getD_dot_crb_coder_mex(N, jtype, Xtree, parent, I, transmissionInertia, q, qd);
toc


%% debug embed matlab coder dH/dq function into single mex

%Using pinnochio to compute the needed quantities for each of the Nt
%q,qd,qdd and qddd
% [~,dFD_dq_2pend,dFD_dqd_2pend,dFD_dtau_2pend,C_bar_2pend,...
%     D_2pend,Cbar_dot_2pend] = AGHF_pinnochio_2pend_mex(urdf_filename, q, qd, qdd, N);
% 
% AGHF_pinnochio_2pend_mex(urdf_filename, q, qd, qdd, N);

%% Compare N
i = 1;

%N symbolic
N_p2p3p4_sym = N_p2p3p4_func(q(1,i), q(2,i), qd(1,i), qd(2,i), ...
    qdd(1,i), qdd(2,i), qddd(1,i), qddd(2,i));

N_Ginv_d_dt_dL_dxd_sym = N_Ginv_d_dt_dL_dxd_func(q(1,i), q(2,i), qd(1,i), qd(2,i), ...
    qdd(1,i), qdd(2,i), qddd(1,i), qddd(2,i));

D_dot_sym = D_dot_sym_func(q(:,i),qd(:,i));
Cbar_dot_sym = Cbar_dot_sym_func(q(:,i),qd(:,i),qdd(:,i));


%N Pinnochio
tic
[~,dFD_dq_pino,dFD_dqd_pino,dFD_dtau_pino,C_bar_pino,...
    D_pino,D_dot_pino,Cbar_dot_pino] = AGHF_pinnochio_mm_mex(urdf_filename, q, qd, qdd);
time_pino = toc



for i = 1:Nt
    %Computing N_{p2p3p4}
    tic
    N_p2p3p4_pino = -dFD_dtau_pino(:,:,i)*dFD_dtau_pino(:,:,i)*dFD_dqd_pino(:,:,i)'*(-2*D_pino(:,:,i)*C_bar_pino(:,i) - 2*D_pino(:,:,i)'*D_pino(:,:,i)*qdd(:,i));
    time_N_p2p3p4_pino(i,1) = toc;
    
    %Computing N_{Ginv*d/dt(dL/dxd)}
    tic
    N_Ginv_d_dt_dL_dxd_pino = dFD_dtau_pino(:,:,i)*dFD_dtau_pino(:,:,i)*...
                            (D_dot_pino(:,:,i)*D_pino(:,:,i)*qdd(:,i) + D_dot_pino(:,:,i)*C_bar_pino(:,i) + ...
                            D_pino(:,:,i)'*D_dot_pino(:,:,i)*qdd(:,i) + D_pino(:,:,i)'*D_pino(:,:,i)*qddd(:,i) + D_pino(:,:,i)'*Cbar_dot_pino(:,i));
    time_N_Ginv_d_dt_dL_dxd_pino(i,1) = toc;
end
