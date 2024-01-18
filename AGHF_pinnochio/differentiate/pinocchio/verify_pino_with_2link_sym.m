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
Nt = 2;
q = rand(model.NB, Nt);
qd = rand(model.NB, Nt);
qdd = rand(model.NB, Nt);
qddd = rand(model.NB, Nt);
tau = rand(model.NB, Nt);

%% Compare mass and coriolis matrices to see if URDF model matches symbolic model
tic
[D_matlab,C_matlab] = HandC(model, q(:,1), qd(:,1))
toc

D_sym = D_2link_Ac_cm(1,1,q(:,1))
C_qd = C_2link_Ac_cm(1, 1, q(:,1), qd(:,1))*qd(:,1);
g = G_2link_Ac_cm(1, 1, q(:,1));
C_sym = C_qd+g

%% Get dD/dq and build D_dot manually

NB = model.NB;
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

% tic
[D,dDdq] = getdHdq_crb_coder_mex(NB, jtype, Xtree, parent, I, transmissionInertia, q(:,1), qd(:,1));
% toc

D_dot_manual = zeros(model.NB,model.NB);
for i = 1:model.NB
    dHdq_q_i = dDdq(:,:,i)*qd(i,1);
    D_dot_manual = D_dot_manual + dHdq_q_i;

% %verifying that pinnochio is taking the tensor-vector 
% % product in the following way below
%     dHdq_q_i = dHdq(:,:,i)*qd;
%     D_dot_BZ(:,i) = dHdq_q_i;
end

%% Compute D_dot for mulitple qs in mex file and compare speed vs regular matlab

tic
[D,D_dot] = getD_dot_crb_coder(NB, jtype, Xtree, parent, I, transmissionInertia, q, qd);
toc

tic
[D_mex,D_dot_mex] = getD_dot_crb_coder_mex(NB, jtype, Xtree, parent, I, transmissionInertia, q, qd);
toc

tic
H_dot = differentiate_Hdot_mex(urdf_filename, q, qd);
toc

%% Get official timings
fprintf('Official Timings')

f1 = @() getD_dot_crb_coder_mex(NB, jtype, Xtree, parent, I, transmissionInertia, q, qd);
timeit(f1)

f2 = @() differentiate_Hdot_mex(urdf_filename, q, qd);
timeit(f2)


%% Compare N
i = 1;

%N symbolic
N_p2p3p4_sym = N_p2p3p4_func(q(1,i), q(2,i), qd(1,i), qd(2,i), ...
    qdd(1,i), qdd(2,i), qddd(1,i), qddd(2,i));

N_Ginv_d_dt_dL_dxd_sym = N_Ginv_d_dt_dL_dxd_func(q(1,i), q(2,i), qd(1,i), qd(2,i), ...
    qdd(1,i), qdd(2,i), qddd(1,i), qddd(2,i));

D_dot_sym = D_dot_sym_func(q(:,i),qd(:,i));
Cbar_dot_sym = Cbar_dot_sym_func(q(:,i),qd(:,i),qdd(:,i));


%N Pinnochio.
tic
[~,dFD_dq_pino,dFD_dqd_pino,dFD_dtau_pino,C_bar_pino,...
    D_pino,~,Cbar_dot_pino] = AGHF_pinnochio_mm_mex(urdf_filename, q, qd, qdd);
time_pino = toc



for i = 1:Nt
    %Computing N_{p2p3p4}
    tic
    N_p2p3p4_pino = -dFD_dtau_pino(:,:,i)*dFD_dtau_pino(:,:,i)*dFD_dqd_pino(:,:,i)'*(-2*D_pino(:,:,i)*C_bar_pino(:,i) - 2*D_pino(:,:,i)'*D_pino(:,:,i)*qdd(:,i));
    time_N_p2p3p4_pino(i,1) = toc;
    
    %Computing N_{Ginv*d/dt(dL/dxd)}
    tic
    N_Ginv_d_dt_dL_dxd_pino = 2*dFD_dtau_pino(:,:,i)*dFD_dtau_pino(:,:,i)*...
                            (D_dot_mex(:,:,i)*D_pino(:,:,i)*qdd(:,i) + D_dot_mex(:,:,i)*C_bar_pino(:,i) + ...
                            D_pino(:,:,i)'*D_dot_mex(:,:,i)*qdd(:,i) + D_pino(:,:,i)'*D_pino(:,:,i)*qddd(:,i) + D_pino(:,:,i)'*Cbar_dot_pino(:,i));
    time_N_Ginv_d_dt_dL_dxd_pino(i,1) = toc;
end

%% Compare pinnochio Cbar_dot with BZ Cbar_dot

[D_BZ,C_BZ,dHdq_BZ,dCdx_BZ,~,~] = differentiate_FDcrb(model, q(:,1), qd(:,1));
Cbar_dot_manual = dCdx_BZ*[qd(:,1);qdd(:,1)];

%% Check forward dynamics computation with Pino

% evaluate in Matlab
qdd_matlab = zeros(model.NB, Nt);
qdd_sym = zeros(model.NB, Nt);
for i = 1:Nt
    qdd_matlab(:,i) = FDab(model, q(:,i), qd(:,i), tau(:,i));
end

for i = 1:Nt
    D_sym = D_2link_Ac_cm(1,1,q(:,i));
    C_sym = C_2link_Ac_cm(1, 1, q(:,i), qd(:,i));
    g_sym = G_2link_Ac_cm(1, 1, q(:,1));
    qdd_sym(:,i) = D_sym \ (tau(:,i) - C_sym*qd(:,i) - g_sym);
end

% evaluate in pinocchio cpp
tic;
qdd_pinocchio = FD_ABA_mex(urdf_filename, q, qd, tau);
pinocchio_run_time = toc;

%% Check L computation 

x = rand(2*NB, Nt);
xd = rand(2*NB, Nt);
xdd = rand(2*NB, Nt);
tau = zeros(NB, Nt);
i = 1;
k = 10000;
G = blkdiag(k*eye(NB),eye(NB));

D_sym = D_2link_Ac_cm(1,1,x(1:NB,i));
C_sym = C_2link_Ac_cm(1, 1, x(1:NB,i), x(NB+1:2*NB,i));
g_sym = G_2link_Ac_cm(1, 1, x(1:NB,i));
D_inv_C_sym(:,i) = D_sym \ (tau(:,i) - C_sym*x(NB+1:2*NB,i) - g_sym);

% F_d = [x(NB+1:2*NB); D_inv_C_sym];

% L = (xd - F_d)' * G * (xd - F_d);
tic
L_pino = get_L_mex(urdf_filename, x(1:NB,:), x(NB+1:2*NB,:), xd(1:NB,:), xd(NB+1:2*NB,:), k);
toc
% [L_pino,xd_m_fd_pino,D_inv_C_pino] = get_L_mex(urdf_filename, x(1:NB,:), x(NB+1:2*NB,:), xd(1:NB,:), xd(NB+1:2*NB,:), k);

% err = L-L_pino


























