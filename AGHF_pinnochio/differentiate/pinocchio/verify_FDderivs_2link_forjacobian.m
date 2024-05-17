clc;
addpath(genpath('../..'))
addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../AGHF_comparisons/urdfs/pendulums')
addpath('../../../spectral/verify_N_pinnochio')
addpath(genpath('../../../new_spectral/'))
addpath('../../../pseudo_spectral/NMT_double_pendulum_pino');
import aghf.sym_generated.*

urdf_filename = 'dpend_v6.urdf';
% urdf_filename = 'pen-3.urdf';

rng(134);
% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% choose Nt random configurations
Nt = 1;

% choose N random configurations
q = rand(model.NB, Nt);
qd = rand(model.NB, Nt);
qdd = rand(model.NB, Nt);
qddd = rand(model.NB, Nt);
k_num = rand(1) * 10000;

%extract model info to pass to get_N
NB = model.NB;

jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

%% Initialize some random initial states
x = rand(2*NB, Nt);
xd = rand(2*NB, Nt);
xdd = rand(2*NB, Nt);
% x = [1;0.1;0.2;0.1];
% xd = [0.1;0.1;0.5;0.9];
% xdd = [0.71;0.91;0.15;0.64];
idx = 1;

%% Now we compute dynamics terms symbolically
m_v = 1;
l_v = 1;
x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');
syms k_s real;
syms t 'real';
syms tau_s real;

D_func = @(q) D_2link_Ac_cm(m_v, l_v, q);
Ce_func = @(q, qd) C_2link_Ac_cm(m_v, l_v, q, qd);
g_func = @(q) G_2link_Ac_cm(m_v, l_v, q);

% D_func = @(q) D_3link_Ac_cm(m_v, l_v, q);
% Ce_func = @(q, qd) C_3link_Ac_cm(m_v, l_v, q, qd);
% g_func = @(q) G_3link_Ac_cm(m_v, l_v, q);

D_s = D_func(x_s(1:NB));
Ce_s = Ce_func(x_s(1:NB), x_s(NB+1:2*NB));
g_s = g_func(x_s(1:NB));
C_s = Ce_s * x_s(NB+1:2*NB) + g_s;
Dinv = inv(D_s);

%% get xp1, xp2 etc
xp1_s = x_s(1:NB);
xp2_s = x_s(NB+1:2*NB);
xdp1_s = xd_s(1:NB);
xdp2_s = xd_s(NB+1:2*NB);
xddp1_s = xdd_s(1:NB);
xddp2_s = xdd_s(NB+1:2*NB);

%% Compute ID and FD
ID = D_s*xd_s(NB+1:2*NB) + C_s;
FD = -D_s\C_s;

dFD_dxp1 = jacobian(FD,xp1_s);
dFD_dxp2 = jacobian(FD,xp2_s);

dID_dxp1 = jacobian(ID,xp1_s);
dID_dxp2 = jacobian(ID,xp2_s);

d2_FD_xp1_xp1 = sym(zeros([NB,NB,NB]));
d2_FD_xp1_xp2 = sym(zeros([NB,NB,NB]));
d2_FD_xp2_xp1 = sym(zeros([NB,NB,NB]));
d2_FD_xp2_xp2 = sym(zeros([NB,NB,NB]));
d2_ID_xp1_xp1 = sym(zeros([NB,NB,NB]));
d2_ID_xp1_xp2 = sym(zeros([NB,NB,NB]));
d2_ID_xp2_xp2 = sym(zeros([NB,NB,NB]));

for i = 1:length(xp1_s)
    d2_FD_xp1_xp1(:,:,i) = diff(dFD_dxp1,xp1_s(i));
    d2_FD_xp1_xp2(:,:,i) = diff(dFD_dxp1,xp2_s(i));
    d2_FD_xp2_xp2(:,:,i) = diff(dFD_dxp2,xp2_s(i));

    d2_ID_xp1_xp1(:,:,i) = diff(dID_dxp1,xp1_s(i));
    d2_ID_xp1_xp2(:,:,i) = diff(dID_dxp1,xp2_s(i));
    d2_ID_xp2_xp2(:,:,i) = diff(dID_dxp2,xp2_s(i));

end

d2_FD_xp1_xp1_eval = double(subs(d2_FD_xp1_xp1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d2_FD_xp1_xp2_eval = double(subs(d2_FD_xp1_xp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d2_FD_xp2_xp2_eval = double(subs(d2_FD_xp2_xp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d2_ID_xp1_xp1_eval = double(subs(d2_ID_xp1_xp1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d2_ID_xp1_xp2_eval = double(subs(d2_ID_xp1_xp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d2_ID_xp2_xp2_eval = double(subs(d2_ID_xp2_xp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dFD_xp1_eval = double(subs(dFD_dxp1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dFD_xp2_eval = double(subs(dFD_dxp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dID_xp1_eval = double(subs(dID_dxp1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dID_xp2_eval = double(subs(dID_dxp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));



%% Compute D_dot and C_dot symbolically, get dD_dq and dC_dq along the way
dD_dq = sym(zeros([NB,NB,NB]));
D_dot = sym(zeros([NB,NB]));

for i = 1:length(x_s(1:NB))
    dD_dq(:,:,i) = diff(D_s, x_s(i));
    D_dot = D_dot + dD_dq(:,:,i)*xd_s(i);
end

dC_dxp1 = jacobian(C_s, x_s(1:NB));
dC_dxp2 = jacobian(C_s, x_s(NB+1:2*NB));

C_dot = dC_dxp1*xd_s(1:NB) + dC_dxp2*xd_s(NB+1:2*NB);

D_dot_symeval = double(subs(D_dot,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
C_dot_symeval = double(subs(C_dot,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

%%

for i = 1:length(xp1_s)
    dDinv_dxp1_sym(:,:,i) = diff(Dinv,xp1_s(i));
    dDinv_dxp1_ana(:,:,i) = -Dinv * dD_dq(:,:,i) * Dinv;
    
end

dDinv_dxp1_sym_eval = double(subs(dDinv_dxp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dDinv_dxp1_ana_eval = double(subs(dDinv_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));



%% Tensor Verification stuff
xp1 = x(1:NB, :);
xp2 = x(NB+1:2*NB, :);
xdp1 = xd(1:NB, :);
xdp2 = xd(NB+1:2*NB, :);
xddp1 = xdd(1:NB, :);
xddp2 = xdd(NB+1:2*NB, :);

dD_dq_eval = double(subs(dD_dq,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

% [dFD_dq,dFD_dqd,dFD_dtau,C_bar,...
%     Cbar_dot, Fd_bot] = AGHF_test_2nd_derivs_pino(urdf_filename, xp1, xp2, xdp1, xdp2);
% 

%% Testing jacobian cpp file
j_type_val = zeros(NB,1);
for i = 1:length(jtype)
    if isequal(jtype{i},'Rx')
        jtype_num = 1;
    elseif isequal(jtype{i},'Ry')
        jtype_num = 2;
    elseif isequal(jtype{i},'Rz')
        jtype_num = 3;
    end

    j_type_val(i) = jtype_num;
end
% 
% [D_f,D_dot_f,dFD_dtau,C_bar,...
%     Cbar_dot, Fd_bot] = AGHF_test_get_D_partials(urdf_filename, k_num, j_type_val, xp1, xp2, xdp1, xdp2);
% % 

% mh = mexhost;
% [~,~,~,~,...
%     ~, ~] = feval(mh,"AGHF_test_jacobianint",urdf_filename, k_num, j_type_val, xp1, xp2, xdp1, xdp2,...
%                                                 xddp1, xddp2);

[~,~,~,~,...
    ~, ~] = AGHF_test_jacobianint(urdf_filename, k_num, j_type_val, xp1.', xp2.', xdp1.', xdp2.',...
                                                xddp1.', xddp2.');
fprintf("Now back in main matlab")
%% Analytically compute ddFD_dqq
d2_FD_xp1_xp1_ana = sym(zeros([NB,NB,NB]));
term2 = sym(zeros([NB,NB,NB]));
for i = 1:length(xp1)
    term2(:,:,i) = dD_dq(:,:,i)*dFD_dxp1;
    % d2_FD_xp1_xp1_ana(:,:,i) = -Dinv * (d2_ID_xp1_xp1(:,:,i) + ...
    %                                     dD_dq(:,:,i)*dFD_xp1 +...
    %                                     squeeze(dD_dq(:,:,:))*dFD_xp1);
                                
end

term3 = permute(term2,[1,3,2]);
% term3 = permute(term2,[3,1,2]);
% term3 = permute(term2,[2,1,3]); %does same as above ???
% term3 = permute(term2,[2,3,1]);
% term3 = permute(term2,[3,2,1]);
% term3 = permute(term2,[1,2,3]);


for i = 1:length(xp1)
    d2_FD_xp1_xp1_ana(:,:,i) = -Dinv * (d2_ID_xp1_xp1(:,:,i) + term2(:,:,i) + term3(:,:,i));
end

d2_FD_xp1_xp1_ana_eval =  double(subs(d2_FD_xp1_xp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]))