close all; clear; clc;

% urdf_filename = 'digit-v3-armfixed.urdf';
urdf_filename = 'kinova.urdf';
% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% unfortunately, pinocchio currently does not support the following properties
if isfield(model, 'transmissionInertia')
    model = rmfield(model, 'transmissionInertia');
end
if isfield(model, 'damping')
    model = rmfield(model, 'damping');
end
if isfield(model, 'friction')
    model = rmfield(model, 'friction');
end

% choose N random configurations
Nt = 100;
q = rand(model.NB, Nt);
qd = rand(model.NB, Nt);
qdd = rand(model.NB, Nt);
qddd = rand(model.NB, Nt);
tau = rand(model.NB, Nt);

%% Verify whether matrix multiplication is faster 
%% Matrix Multiplication

time_N_p2p3p4_mm = zeros(Nt,1);
total_time_mm = zeros(Nt,1);

%Using pinnochio to compute the needed quantities for each of the Nt
%q,qd,qdd and qddd
tic
[~,dFD_dq_mm,dFD_dqd_mm,dFD_dtau_mm,C_bar_mm,...
    D_mm,D_dot_mm,Cbar_dot_mm] = AGHF_pinnochio_mm_mex(urdf_filename, q, qd, qdd);
time_pino_mm = toc

for i = 1:Nt
    %Computing N_{p2p3p4}
    tic
    N_p2p3p4_mm = -dFD_dtau_mm(:,:,i)*dFD_dtau_mm(:,:,i)*dFD_dqd_mm(:,:,i)'*(-2*D_mm(:,:,i)*C_bar_mm(:,i) - 2*D_mm(:,:,i)'*D_mm(:,:,i)*qdd(:,i));
    time_N_p2p3p4_mm(i,1) = toc;
    
    %Computing N_{Ginv*d/dt(dL/dxd)}
    tic
    N_Ginv_d_dt_dL_dxd_mm = 2*dFD_dtau_mm(:,:,i)*dFD_dtau_mm(:,:,i)*...
                            (D_dot_mm(:,:,i)*D_mm(:,:,i)*qdd(:,i) + D_dot_mm(:,:,i)*C_bar_mm(:,i) + ...
                            D_mm(:,:,i)'*D_dot_mm(:,:,i)*qdd(:,i) + D_mm(:,:,i)'*D_mm(:,:,i)*qddd(:,i) + D_mm(:,:,i)'*Cbar_dot_mm(:,i));
    time_N_Ginv_d_dt_dL_dxd_mm(i,1) = toc;
end

%getting total and average time to compute N Nt times
total_time_mm = time_pino_mm + sum(time_N_p2p3p4_mm) + sum(time_N_Ginv_d_dt_dL_dxd_mm)
mean_time_mm = total_time_mm/Nt


%% Pinnochio for as many computations as possible

time_N_p2p3p4 = zeros(Nt,1);
time_N_Ginv_d_dt_dL_dxd = zeros(Nt,1);

%Using pinnochio to compute the needed quantities for each of the N
%q,qd,qdd and qddd
tic
[~,dFD_dq,dFD_dqd,dFD_dtau,C_bar,D,g,...
DTC_bar,D_ddq,DTD_ddq,D_dot,Cbar_dot,...
DTD_dot_dq,DTD_dddq,DT_Cbar_dot] = AGHF_pinnochio_mex(urdf_filename, q, qd, qdd, qddd);
time_pino = toc

for i = 1:Nt
%Computing N_{p2p3p4}
    tic
    N_p2p3p4 = -dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*dFD_dqd(:,:,i)'*(-2*DTC_bar(:,i) - 2*DTD_ddq(:,i));
    time_N_p2p3p4(i,1) = toc;
    
    %Computing N_{Ginv*d/dt(dL/dxd)}
    tic
%     N_Ginv_d_dt_dL_dxd_mm = dFD_dtau_mm(:,:,i)*dFD_dtau_mm(:,:,i)*...
%                             (D_dot_mm(:,:,i)*D_mm(:,:,i)*qdd(:,i) + D_dot_mm(:,:,i)*C_bar_mm(:,i) + ...
%                             D_mm(:,:,i)'*D_dot_mm(:,:,i)*qdd(:,i) + D_mm(:,:,i)'*D_mm(:,:,i)*qddd(:,i) + D_mm(:,:,i)'*Cbar_dot_mm(:,i));

    N_Ginv_d_dt_dL_dxd = 2*dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*...
                            (D_dot(:,:,i)*D_ddq(:,i) + D_dot(:,:,i)*C_bar(:,i) + DTD_dot_dq(:,i) + DTD_dddq(:,i) + DT_Cbar_dot(:,i));
    time_N_Ginv_d_dt_dL_dxd(i,1) = toc;
end

%getting total and average time to compute N Nt times
total_time = time_pino + sum(time_N_p2p3p4) + sum(time_N_Ginv_d_dt_dL_dxd)
mean_time = total_time/Nt


%% Test that getdHdq_crb returns correct values
tic
[~,~,dHdq_1,~] = differentiate_FDcrb(model, q(:,1), qd(:,1));
toc

tic
[~,dHdq_2] = getdHdq_crb(model, q(:,1), qd(:,1));
toc

%% matlab coder C++ version timing comparison

N = model.NB;
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,N);

tic
[H,dHdq] = getdHdq_crb_coder(N, jtype, Xtree, parent, I, transmissionInertia, q, qd);
toc

tic
[H_mex,dHdq_mex] = getdHdq_crb_coder_mex(N, jtype, Xtree, parent, I, transmissionInertia, q, qd);
toc

%% Verify RNEA results of matrix vector products

%D'*C_bar
DTC_bar_mat = D'*C_bar;
res = DTC_bar_mat - DTC_bar;

%D*ddq
D_ddq_mat = D*qdd;
res = D_ddq_mat - D_ddq;

% D'*D*ddq
DTD_ddq_mat = D'*D*qdd;
res = DTD_ddq_mat - DTD_ddq;

% D'*D_dot*ddq
DTD_dot_dq_mat = D'*D_dot*qdd;
res = DTD_dot_dq_mat - DTD_dot_dq;

% D'*D*dddq
DTD_dddq_mat = D'*D*qddd;
res = DTD_dddq_mat - DTD_dddq;

% D'*Cbar_dot
DT_Cbar_dot_mat = D'*Cbar_dot;
res = DT_Cbar_dot_mat - DT_Cbar_dot
