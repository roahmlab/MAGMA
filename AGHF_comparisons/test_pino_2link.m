close all; clear; clc;

%add paths with symbolic fucntions for 2 link dynamics and extracted terms
%of the AGHF to verify correctness
% addpath('../../../aghf_c/urdf_aghf/n_link/sym_generated')
% addpath('../../../aghf_c/urdf_aghf/urdf')
% addpath('../../../spectral/verify_N_pinnochio')

urdf_filename = '/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_comparisons/GPOPS/util/urdfs/n_link_pendulum/dpend_v6.urdf';

% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% choose N random configurations
Nt = 1;
q = rand(model.NB, Nt);
qd = rand(model.NB, Nt);
qdd = rand(model.NB, Nt);
qddd = rand(model.NB, Nt);
tau = rand(model.NB, Nt);

q = [-1.57079632679490,0;-1.30899693899575,0;-1.04719755119660,0;-0.785398163397448,0;-0.523598775598299,0;-0.261799387799149,0;0,0;0.261799387799150,0;0.523598775598299,0;0.785398163397448,0;1.04719755119660,0;1.30899693899575,0;1.57079632679490,0]';
qd = [0,0;0,0;0,0;0,0;0,0;0,0;0,0;0,0;0,0;0,0;0,0;0,0;0,0]';
tau = [-1,-1;-0.833333333333333,-0.833333333333333;-0.666666666666667,-0.666666666666667;-0.500000000000000,-0.500000000000000;-0.333333333333333,-0.333333333333333;-0.166666666666667,-0.166666666666667;0,0;0.166666666666667,0.166666666666667;0.333333333333333,0.333333333333333;0.500000000000000,0.500000000000000;0.666666666666667,0.666666666666667;0.833333333333333,0.833333333333333;1,1]';


%% Compare mass and coriolis matrices to see if URDF model matches symbolic model
tic
[D_matlab,C_matlab] = HandC(model, q(:,1), qd(:,1))
toc

D_sym = D_2link_Ac_cm(1,1,q(:,1))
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
[D,dDdq] = getdHdq_crb_coder_mex(N, jtype, Xtree, parent, I, transmissionInertia, q(:,1), qd(:,1));
toc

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
[D,D_dot] = getD_dot_crb_coder(N, jtype, Xtree, parent, I, transmissionInertia, q, qd);
toc

tic
[D_mex,D_dot_mex] = getD_dot_crb_coder_mex(N, jtype, Xtree, parent, I, transmissionInertia, q, qd);
toc
