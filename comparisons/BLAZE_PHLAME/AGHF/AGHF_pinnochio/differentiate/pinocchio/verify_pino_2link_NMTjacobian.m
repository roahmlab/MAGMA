clc;
addpath(genpath('../..'))
addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../spectral/verify_N_pinnochio')
addpath(genpath('../../../new_spectral/'))
addpath('../../../pseudo_spectral/NMT_double_pendulum_pino');
addpath('../../../pseudo_spectral/cheb_helper_functions/');
import aghf.sym_generated.*
addpath('../../../pseudo_spectral/cheb_helper_functions/');

urdf_filename = 'dpend_v6.urdf';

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
% k_num = rand(1) * 10000;
k_num = 1e4;

%extract model info to pass to get_N
NB = model.NB;

%% Compare mass and coriolis matrices to see if URDF model matches symbolic model

[D_matlab,C_matlab] = HandC(model, q(:,1), qd(:,1));

D_sym = D_2link_Ac_cm(1,1,q(:,1));
C_qd = C_2link_Ac_cm(1, 1, q(:,1), qd(:,1))*qd(:,1);
g = G_2link_Ac_cm(1, 1, q(:,1));
C_sym = C_qd+g;

jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

%% Verify that symbolic NMT matches Pino NMT
% x = rand(2*NB, Nt);
% xd = rand(2*NB, Nt);
% xdd = rand(2*NB, Nt);

x = [-0.314159265358979; 1.57079632679490; 0; 0];
xd = [0.959985291891462; -1.73662970738165; 0; 0];
xdd = [0.312701213568265; 1.77991061726673; 0; 0];

% x = [0.9425, 1.5708, 0, 0]';
% xd = [2.2479, -4.5466, 0, 0]';
% xdd = [8.2744, -31.9392, 0, 0]';


idx = 1;
NMT_sym_eval = double_pend_NMT(k_num, x(:,idx), xd(:,idx), xdd(:,idx));

NMT_pino = get_NMT_pino(urdf_filename, x, xd, xdd, k_num, NB, ...
    jtype, Xtree, parent, I, transmissionInertia);

err_NMT = norm(NMT_pino(:, idx) - NMT_sym_eval);
fprintf("err_NMT: %f \n ", err_NMT);

%% Now we compute NMT symbolically
m_v = 1;
l_v = 1;

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');
syms k_s real;
syms t 'real';
syms tau_s real;

% Block to generate time derivatives of f(x(t)) symbolically
X_t = sym(zeros(2 * NB, 1));
Xd_t = sym(zeros(2 * NB, 1));
Xdd_t = sym(zeros(2 * NB, 1));
% Make the symbols functions of time
for ii = 1 : 2 * NB
    X_t(ii) = str2sym(['x', num2str(ii), '(t)']);
    Xd_t(ii) = str2sym(['xd', num2str(ii), '(t)']);
    Xdd_t(ii) = str2sym(['xdd', num2str(ii), '(t)']);
end
assumeAlso(X_t, 'real')
assumeAlso(Xd_t, 'real')
assumeAlso(Xdd_t, 'real')

% diff_vars contains symbolic variables that will be
% produced when we differentiate pL_pxd by time
diff_vars = [];
for ii = 1 : 2 * NB
    diff_vars = [diff_vars; diff(X_t(ii), t)];
end
for ii = 1 : 2 * NB
    diff_vars = [diff_vars; diff(Xd_t(ii), t)];
end
diff_vars = [diff_vars; X_t; Xd_t; Xdd_t];

% new_vars containts variables that will be used
% to replace diff_vars. For example, diff(x1(t), t)
% will be replaced by xd(1)
new_vars = [xd_s; xdd_s; x_s; xd_s; xdd_s];

G_diag = blkdiag(diag(k_s*ones(NB,1)),diag(ones(NB,1)));

D_func = @(q) D_2link_Ac_cm(m_v, l_v, q);
Ce_func = @(q, qd) C_2link_Ac_cm(m_v, l_v, q, qd);
g_func = @(q) G_2link_Ac_cm(m_v, l_v, q);

D_s = D_func(x_s(1:NB));
Ce_s = Ce_func(x_s(1:NB), x_s(NB+1:2*NB));
g_s = g_func(x_s(1:NB));
C_s = Ce_s * x_s(NB+1:2*NB) + g_s;

Fd = simplify([x_s((NB+1):end); D_s\(-C_s)]);
F_bar_inv = blkdiag(eye(NB), D_s);
G = F_bar_inv' * G_diag * F_bar_inv;
L = (xd_s-Fd).'*G*(xd_s-Fd);
G_inv = inv(G);

ID = D_s*xd_s(NB+1:2*NB) + C_s;

% Building d/dt (dL / dxd)
pL_pxd = jacobian(L, xd_s).';
pL_pxd_f = subs(pL_pxd, [x_s; xd_s], [X_t; Xd_t]);
dt_pL_pxd_f = diff(pL_pxd_f , t);
% replace back with the symbols that correspond to the diff(.)
dt_pL_pxd = subs(dt_pL_pxd_f, diff_vars, new_vars);
% building dL / dx
pL_px = jacobian(L, x_s).';

% building NMT (or the RHS of the pde)
NMT_sym = G_inv * (dt_pL_pxd - pL_px);
Ginv_dt_pL_pxd = G_inv * dt_pL_pxd;
Ginv_pL_px = G_inv * (pL_px);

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

%verify D_dot and C_dot are constructed correctly
[~, N_pino, M_pino, T_pino, ...
    N_Ginv_d_dt_dL_dxd_pino, N_p2p3p4_pino_pino, ...
    G_inv_dL_dx_pino, ...
    dg1_pino, dg2_pino, dg3_pino,...
    p2_top_pino,...
    p3_top_pino, ...
    p4_top_pino, ...
    p2_bot_N_pino, ...
    p4_bot_N_pino,...
    G_pino, ...
    G_inv_pino, D_dot_pino, C_dot_pino] = get_NMT_pino(urdf_filename, x, xd, xdd, k_num, NB, ...
    jtype, Xtree, parent, I, transmissionInertia);

D_dot_symeval = double(subs(D_dot,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
C_dot_symeval = double(subs(C_dot,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

err_D_dot = D_dot_symeval - D_dot_pino(:,:,idx)
err_C_dot = C_dot_symeval - C_dot_pino(:,idx)

%% Tensor Verification stuff
xp1 = x(1:NB, :);
xp2 = x(NB+1:2*NB, :);
xdp1 = xd(1:NB, :);
xdp2 = xd(NB+1:2*NB, :);
xddp1 = xdd(1:NB, :);
xddp2 = xdd(NB+1:2*NB, :);

dD_dq_eval = double(subs(dD_dq,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

[dFD_dq,dFD_dqd,dFD_dtau,C_bar,...
    Cbar_dot, Fd_bot] = AGHF_test_2nd_derivs_pino(urdf_filename, xp1, xp2, xdp1, xdp2);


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

%compute differentiation matrix
% N = Nt + 1; %number of pseudospectral nodes
N = 4; %testing
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D_diff = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2_diff = D_diff*D_diff;

D_ps = D_diff(2:end-1,2:end-1);
D2_ps = D2_diff(2:end-1,2:end-1);

% 
[D_f,D_dot_f,dFD_dtau,C_bar,...
    Cbar_dot, Fd_bot] = AGHF_test_get_D_partials(urdf_filename, k_num, j_type_val, xp1, xp2, xdp1, xdp2);
% 

[D_f,D_dot_f,dFD_dtau,NMT_jac_ana,...
    Cbar_dot, Fd_bot] = AGHF_test_jacobianint(urdf_filename, k_num, j_type_val, xp1.', xp2.', xdp1.', xdp2.',...
                                                xddp1.', xddp2.', D_ps, D2_ps);
%% Test tensor constraction stuff

% % Initialize a 3x3x1 tensor (3D array in MATLAB)
% tensorA = cat(3, [1, 2, 3; 4, 5, 6; 7, 8, 9]);
        tensorA = zeros(3, 3, 2);

%Manually set the tensor values
tensorA(:, :, 1) = [1, 3, 5;
                    7, 9, 11;
                    13, 15, 17];
                
tensorA(:, :, 2) = [2, 4, 6;
                    8, 10, 12;
                    14, 16, 18];


% Initialize a 3x5 matrix
tensorB = [1, 2, 3, 4, 5;
           6, 7, 8, 9, 10;
           11, 12, 13, 14, 15];

for i = 1:size(tensorA,3)
    tensorA(:,:,i)*tensorB
end


% tensorC = zeros(3, 3, 3, 2);
% 
% % Manually set the values of the tensor
% % Set the values for the 4D tensor explicitly slice-by-slice
% tensorC(:, :, 1, 1) = [1, 3, 5;
%                        7, 9, 11;
%                        13, 15, 17];
% 
% tensorC(:, :, 2, 1) = [19, 21, 23;
%                        25, 27, 29;
%                        31, 33, 35];
% 
% tensorC(:, :, 3, 1) = [37, 39, 41;
%                        43, 45, 47;
%                        49, 51, 53];
% 
% tensorC(:, :, 1, 2) = [2, 4, 6;
%                        8, 10, 12;
%                        14, 16, 18];
% 
% tensorC(:, :, 2, 2) = [20, 22, 24;
%                        26, 28, 30;
%                        32, 34, 36];
% 
% tensorC(:, :, 3, 2) = [38, 40, 42;
%                        44, 46, 48;
%                        50, 52, 54];

% tensorC(:,:,1,1)

tensorD(:,:,1) = [1,2;3,4];
tensorD(:,:,2) = [5,6;7,8];
% tensorD(:,:,3) = [9,10;11,12];

tensorC = randi(5,2,2,2,2)
tensorC(:,:,1,1)

S_i = [2;1];
for k1 = 1:size(tensorC,3)
    for k2 = 1:size(tensorC,4)
      test_contract(:,k1,k2) = tensorC(:,:,k1,k2) * S_i;
    end
end

test_contract
[tensorD_rec,tensorC_rec,~,~,...
    ~, ~] = play_with_tensors(urdf_filename, xp1, xp2, xdp1, xdp2, tensorD, tensorC);

%% COMPUTE JACOBIAN TERMS

NMT_jac_x = jacobian(NMT_sym,x_s);
NMT_jac_xd = jacobian(NMT_sym,xd_s);
NMT_jac_xdd = jacobian(NMT_sym,xdd_s);

%% Test dNMT_d(xp1)

%get xp1, xp2 etc
xp1 = x_s(1:NB);
xp2 = x_s(NB+1:2*NB);
xdp1 = xd_s(1:NB);
xdp2 = xd_s(NB+1:2*NB);
xddp1 = xdd_s(1:NB);
xddp2 = xdd_s(NB+1:2*NB);

%split up NMT into parts for easier debugging
NMT_a = Ginv_dt_pL_pxd;
NMT_b = Ginv_pL_px;

%compute gamma term
gamma = ((D_dot).'*(D_s*xdp2 + C_s) + D_s*(D_dot*xdp2 + D_s*xddp2 + C_dot));
d_gamma_dxp1_sym = jacobian(gamma, xp1);

%compute DTD_inv and its derivatives
DTD_inv = inv(D_s*D_s);
dDTDinv_dxp1_sym = sym(zeros([NB,NB,NB]));
dDTD_dxp1_gamma = sym(zeros([NB,NB]));

% for i = 1:length(x_s(1:NB))
%     dDTD_dxp1(:,:,i) = diff(DTD_inv, x_s(i));
%     dDTD_dxp1_gamma = dDTD_dxp1_gamma + dDTD_dxp1(:,:,i)*gamma(i);
% end

for i = 1:length(x_s(1:NB))
    dDTDinv_dxp1_sym(:,:,i) = diff(DTD_inv, x_s(i));
    dDTD_dxp1_gamma(:,i) = dDTDinv_dxp1_sym(:,:,i)*gamma;
end

%test NMT_a analytical is correct
NMT_a_ana = sym(zeros(length(NMT_a),1));
NMT_a_ana(1:NB) = 2*(xddp1-xdp2);
NMT_a_ana(NB+1:2*NB) = 2*DTD_inv*gamma;
NMT_a_sym_eval = double(subs(NMT_a,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

NMT_a_ana_eval = double(subs(NMT_a_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

NMT_a_err = NMT_a_ana_eval - NMT_a_sym_eval;

%% Verifying the computation of dDTDinv_dxp1 with the terms we have access to with pinnochio

dDinv_dxp1_ana = sym(zeros([NB,NB,NB]));
dDinv_dxp1_sym = sym(zeros([NB,NB,NB]));
dDTDinv_dxp1_ana = sym(zeros([NB,NB,NB]));
dD_dq_m_D_test = sym(zeros([NB,NB,NB]));
Dinv = inv(D_s);

for i = 1:length(xp1)
    dDinv_dxp1_sym(:,:,i) = diff(Dinv,xp1(i));
    dDinv_dxp1_ana(:,:,i) = -Dinv * dD_dq(:,:,i) * Dinv;
    dD_dq_m_D_test(:,:,i) = D_s * dD_dq(:,:,i) * D_s;
    dDTDinv_dxp1_ana(:,:,i) = dDinv_dxp1_ana(:,:,i) * Dinv + Dinv * dDinv_dxp1_ana(:,:,i);
end

dDinv_dxp1_sym_eval = double(subs(dDinv_dxp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dDinv_dxp1_ana_eval = double(subs(dDinv_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dDTDinv_dxp1_sym_eval = double(subs(dDTDinv_dxp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dDTDinv_dxp1_ana_eval = double(subs(dDTDinv_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dD_dq_m_D_test_eval = double(subs(dD_dq_m_D_test,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]))

dDinv_dxp1_sym_eval - dDinv_dxp1_ana_eval

dDTDinv_dxp1_sym_eval - dDTDinv_dxp1_ana_eval



%% COMPUTE dNMT_a_dxp1
% verify jacobian term dNMT_a_dxp1
dNMT_a_dxp1_sym = jacobian(NMT_a, x_s(1:NB));
dNMT_a_dxp1_ana = sym(zeros(length(NMT_a),length(xp1)));
dNMT_a_dxp1_ana(NB+1:2*NB,:) = 2*(dDTD_dxp1_gamma + DTD_inv*d_gamma_dxp1_sym);

% dNMT_a_dxp1_ana = jacobian(NMT_a_ana, x_s(1:NB));

dNMT_a_dxp1_sym_eval = double(subs(dNMT_a_dxp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_a_dxp1_ana_eval = double(subs(dNMT_a_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dNMT_a_dxp1_err = dNMT_a_dxp1_ana_eval - dNMT_a_dxp1_sym_eval;

%% Properly computing d_gamma_a_dxp1, with d(D_dot)_dxp1 (NEED TO DO PINNOCHIO VERIFICATION)

%compute reference symbolic term for verification (first part of gamma)
gamma_a = (D_dot)*(D_s*xdp2 + C_s);
d_gamma_a_dxp1_sym = jacobian(gamma_a,xp1);
dgamma_a_p1 = sym(zeros([NB,NB]));
dgamma_a_p2 = sym(zeros([NB,NB]));
dD_dxp1_times_xdp2 = sym(zeros([NB,NB]));
D_xdp2_p_C = (D_s*xdp2 + C_s);

%compute d(D_dot)_dxp1 symbolically
for i = 1:length(x_s(1:NB))
    dDdot_dq(:,:,i) = diff(D_dot, x_s(i));
    dgamma_a_p1(:,i) = dDdot_dq(:,:,i)*D_xdp2_p_C;
    dD_dxp1_times_xdp2(:,i) = dD_dq(:,:,i) * xdp2;

    % dgamma_a_p1 = dgamma_a_p1 + dDdot_dq(:,:,i)*D_xdp2_p_C(i);
    % dD_dxp1_times_xdp2 = dD_dxp1_times_xdp2 + dD_dq(:,:,i)*xdp2(i);
    
end

dDdot_dq_eval = double(subs(dDdot_dq,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
D_dot_eval = double(subs(D_dot,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dgamma_a_p2 = D_dot * (dD_dxp1_times_xdp2 + dC_dxp1);
d_gamma_a_dxp1_ana = dgamma_a_p1 + dgamma_a_p2;

dgamma_a_p1_eval = double(subs(dgamma_a_p1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dgamma_a_p2_eval = double(subs(dgamma_a_p2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d_gamma_a_dxp1_sym_eval = double(subs(d_gamma_a_dxp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_gamma_a_dxp1_ana_eval = double(subs(d_gamma_a_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));


d_gamma_a_dxp1_err = d_gamma_a_dxp1_sym_eval - d_gamma_a_dxp1_ana_eval;

%% Verify Featherstone double derivative for computing d_Ddot/dq
xp1_n = x(1:NB, :);
xp2_n = x(NB+1:2*NB, :);
ddD_ddq = sym(zeros([NB,NB,NB,NB]));
dDdot_dq_ana = sym(zeros([NB,NB,NB]));

%right tensor multiplication to reproduce dDdot_dq analytically
for i = 1:length(x_s(1:NB))
    ddD_ddq(:,:,:,i) = diff(dD_dq, x_s(i));  
    for j = 1:length(x_s(1:NB))
        dDdot_dq_ana(:,j,i) = squeeze(ddD_ddq(:,j,:,i)) * xdp1;
    end
    % squeeze(ddD_ddq(:,i,:,i)) * xdp1
end
dDdot_dq;
dDdot_dq_ana;
dDdot_dq - dDdot_dq_ana;

dDdot_dq_eval = double(subs(dDdot_dq,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

[H_f,C_f,dHdq_f,dCdx_f,ddHddq_f,ddCddx_f] = differentiate_FDcrb(model, xp1_n, xp2_n);

[H_f2,dHdq_f2,ddHddq_f2] = get_D_derivs(model, xp1_n);

ddHddq_eval = double(subs(ddD_ddq,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
% d_gamma_a_dxp1_ana_eval = double(subs(d_gamma_a_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

ddHddq_f - ddHddq_eval;

%% Verify Featherstone/Pinocchio implementation for computing d_Cdot/dxp1 and d_Cdot/dxp2 (can compute both with pinocchio RNEA2D. The tensor multiplication should work out well)
dCdot_dxp1 = jacobian(C_dot,xp1);
dCdot_dxp2 = jacobian(C_dot,xp2);
ddC_ddxp1 = sym(zeros([NB,NB,NB]));
ddC_dxp2_dxp1 = sym(zeros([NB,NB,NB]));

for i = 1: length(x_s(1:NB))
    %d_Cdot/dxp1
    ddC_ddxp1(:,:,i) = diff(dC_dxp1,xp1(i));
    ddC_dxp2_dxp1(:,:,i) = diff(dC_dxp2,xp1(i));
    dCdot_dxp1_ana(:,i) = ddC_ddxp1(:,:,i)*xdp1 + ddC_dxp2_dxp1(:,:,i)*xdp2;

    %d_Cdot/dxp2
    ddC_ddxp2(:,:,i) = diff(dC_dxp2,xp2(i));
    ddC_dxp1_dxp2(:,:,i) = diff(dC_dxp1,xp2(i));
    dCdot_dxp2_ana(:,i) = ddC_dxp1_dxp2(:,:,i)*xdp1 + ddC_ddxp2(:,:,i)*xdp2;
end

% jacobian(dC_dxp1*xd_s(1:NB),xp1)
dCdot_dxp1_ana - dCdot_dxp1;

dCdot_dxp2_ana - dCdot_dxp2;

%permuting ddC_dxp1_dxp2 to get ddC_dxp2_dxp1
permute(ddC_dxp1_dxp2,[1,3,2]) - ddC_dxp2_dxp1;

ddC_ddxp1_eval = double(subs(ddC_ddxp1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]))
ddC_dxp1_dxp2_eval = double(subs(ddC_dxp1_dxp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]))
ddC_dxp2_dxp1_eval = double(subs(ddC_dxp2_dxp1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]))
ddC_ddxp2_eval = double(subs(ddC_ddxp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]))

%% Properly computing d_gamma_b_dxp1

%compute reference symbolic term for verification (first part of gamma)
Ddot_xdp2_p_D_xddp2_p_Cdot = D_dot*xdp2 + D_s*xddp2 + C_dot;
gamma_b = D_s * Ddot_xdp2_p_D_xddp2_p_Cdot;
d_gamma_b_dxp1_sym = jacobian(gamma_b,xp1);
dgamma_b_p1 = sym(zeros([NB,NB]));
dDdot_dxp1_xdp2 = sym(zeros([NB,NB]));
dD_dxp1_xddp2 = sym(zeros([NB,NB]));

for i = 1:length(x_s(1:NB))
    dgamma_b_p1(:,i) = dD_dq(:,:,i)*Ddot_xdp2_p_D_xddp2_p_Cdot;
    dDdot_dxp1_xdp2(:,i) = dDdot_dq(:,:,i)*xdp2;
    dD_dxp1_xddp2(:,i) = dD_dq(:,:,i)*xddp2;
end

dgamma_b_p2 = D_s*(dDdot_dxp1_xdp2 + dD_dxp1_xddp2 + dCdot_dxp1);

d_gamma_b_dxp1_ana = dgamma_b_p1 + dgamma_b_p2;

d_gamma_b_dxp1_sym_eval = double(subs(d_gamma_b_dxp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_gamma_b_dxp1_ana_eval = double(subs(d_gamma_b_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d_gamma_b_dxp1_err = d_gamma_b_dxp1_sym_eval - d_gamma_b_dxp1_ana_eval

%% Checking the whole d_gamma_dxp1

d_gamma_dxp1_ana = d_gamma_a_dxp1_ana + d_gamma_b_dxp1_ana;

d_gamma_dxp1_sym_eval = double(subs(d_gamma_dxp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_gamma_dxp1_ana_eval = double(subs(d_gamma_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d_gamma_dxp1_err = d_gamma_dxp1_sym_eval - d_gamma_dxp1_ana_eval


%% COMPUTE dNMT_a_dxp2 

dNMT_a_dxp2_sym = jacobian(NMT_a, xp2);

d_gamma_dxp2_sym = jacobian(gamma,xp2);

d_gamma_dxp2_ana = D_dot*dC_dxp2 + D_s*dCdot_dxp2;

d_gamma_dxp2_sym_eval = double(subs(d_gamma_dxp2_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_gamma_dxp2_ana_eval = double(subs(d_gamma_dxp2_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d_gamma_dxp2_err = d_gamma_dxp2_sym_eval - d_gamma_dxp2_ana_eval

dNMT_a_dxp2_ana = [zeros(NB,2); 2*DTD_inv * d_gamma_dxp2_ana];

dNMT_a_dxp2_sym_eval = double(subs(dNMT_a_dxp2_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_a_dxp2_ana_eval = double(subs(dNMT_a_dxp2_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));


dNMT_a_dxp2_err = dNMT_a_dxp2_sym_eval - dNMT_a_dxp2_ana_eval

%% COMPUTE dNMT_b_dxp1 alpha terms (Need FD derivatives)

FD = D_s\C_s;
% FD = D_s\C_s;
D_2C_p_2D_xdp2 = D_s.' * (2*C_s + 2*D_s*xdp2);
d_FD_xp1 = jacobian(FD,xp1);
d_FD_xp2 = jacobian(FD,xp2);

d_ID_xp1 = jacobian(ID,xp1);
d_ID_xp2 = jacobian(ID,xp2);

alpha1 = d_FD_xp1.'*D_2C_p_2D_xdp2;
alpha2 = d_FD_xp2.'*D_2C_p_2D_xdp2;

alpha1_eval = double(subs(alpha1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
alpha2_eval = double(subs(alpha2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d_alpha1_dxp1_sym = jacobian(alpha1, xp1);
d_alpha2_dxp1_sym = jacobian(alpha2, xp1);

d2_FD_xp1_xp1 = sym(zeros([NB,NB,NB]));
d2_FD_xp2_xp1 = sym(zeros([NB,NB,NB]));
d_alpha1_xp1_a = sym(zeros([NB,NB]));
d_alpha2_xp1_a = sym(zeros([NB,NB]));
d_alpha1_xp1_b = sym(zeros([NB,NB]));
d_alpha2_xp1_b = sym(zeros([NB,NB]));
dD_dxp1_2C_p_2D_xdp2 = sym(zeros([NB,NB]));
dD_dxp1_2C_p_2D_xdp2 = sym(zeros([NB,NB]));

twoC_p_2D_xdp2 = 2*C_s + 2*D_s*xdp2;

for i = 1:length(xp1)
    d2_FD_xp1_xp1(:,:,i) = diff(d_FD_xp1.',xp1(i));
    d2_FD_xp2_xp1(:,:,i) = diff(d_FD_xp2.',xp1(i));
    % d2_FD_xp1_xp1(:,:,i) = diff(d_FD_xp1.',xp1(i));
    % d2_FD_xp2_xp1(:,:,i) = diff(d_FD_xp2.',xp1(i));

    d2_ID_xp1_xp1(:,:,i) = diff(d_ID_xp1,xp1(i));
    d2_ID_xp1_xp2(:,:,i) = diff(d_ID_xp1,xp2(i));
    d2_ID_xp2_xp2(:,:,i) = diff(d_ID_xp2,xp2(i));

    d_alpha1_xp1_a(:,i) = d2_FD_xp1_xp1(:,:,i) * D_2C_p_2D_xdp2;
    d_alpha2_xp1_a(:,i) = d2_FD_xp2_xp1(:,:,i) * D_2C_p_2D_xdp2;

    

    %computing terms for d_alpha1_b and d_alpha2_b
    dD_dxp1_2C_p_2D_xdp2(:,i) = dD_dq(:,:,i) * twoC_p_2D_xdp2;

end

d_alpha1_xp1_b = d_FD_xp1.' * (dD_dxp1_2C_p_2D_xdp2 + D_s*(2*dC_dxp1 + 2*dD_dxp1_times_xdp2));
d_alpha2_xp1_b = d_FD_xp2.' * (dD_dxp1_2C_p_2D_xdp2 + D_s*(2*dC_dxp1 + 2*dD_dxp1_times_xdp2));

d_alpha1_dxp1_ana = d_alpha1_xp1_a + d_alpha1_xp1_b;
d_alpha2_dxp1_ana = d_alpha2_xp1_a + d_alpha2_xp1_b;

d_alpha1_xp1_a_eval = double(subs(d_alpha1_xp1_a,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_alpha1_xp1_b_eval = double(subs(d_alpha1_xp1_b,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

% evaluate accuracy
d_alpha1_dxp1_ana_eval = double(subs(d_alpha1_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_alpha1_dxp1_sym_eval = double(subs(d_alpha1_dxp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d_alpha2_dxp1_ana_eval = double(subs(d_alpha2_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_alpha2_dxp1_sym_eval = double(subs(d_alpha2_dxp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d_alpha2_dxp1_ana_eval - d_alpha2_dxp1_sym_eval
d_alpha2_dxp1_ana_eval - d_alpha2_dxp1_sym_eval

% d_alpha1_a_dxp1 = 

% dD_dxp1_times_xdp2

%% COMPUTE dNMT_b_dxp1 capital Gamma terms

dD_dxp1_xp2_p_FD = sym(zeros(NB,NB));
dD_dxp1_d_FD_xp1 = sym(zeros(NB,NB,NB));
d__dD_dxp1_xp2_p_FD__dxp1 = sym(zeros(NB,NB,NB));

%Frst verify that capital Gamma is computed well
for i = 1:length(xp1)
    dD_dxp1_xp2_p_FD(:,i) = dD_dq(:,:,i)*(xdp2 + FD);
end

Gamma = 2*(1/k_num) * (eye(length(xp1))) * dD_dxp1_xp2_p_FD.'*D_s*(xdp2 + FD);
Gamma_eval = double(subs(Gamma,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]))

%verify that that term matches T_pino
-[Gamma_eval;zeros(length(xp1),1)] - T_pino


%compute dGamma_dxp1_a
d_Gamma_dxp1_sym = jacobian(Gamma, xp1);

for i = 1:length(xp1)
    dD_dxp1_d_FD_xp1(:,:,i) = dD_dq(:,:,i)*d_FD_xp1;
end


for i = 1:length(x_s(1:NB))
    for j = 1:length(x_s(1:NB))
        ddD_ddxp1_xdp2_p_FD(:,i,j) = squeeze(ddD_ddq(:,:,i,j)) * (xdp2 + FD); %correct tensor multiplication order
    end
    
    %verify that the d/xp1(dD_dxp1_xp2_p_FD) is correct
    d__dD_dxp1_xp2_p_FD__dxp1(:,:,i) = diff(dD_dxp1_xp2_p_FD,xp1(i));
end

ddD_ddxp1_xdp2_p_FD_eval = double(subs(ddD_ddxp1_xdp2_p_FD,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));


d__dD_dxp1_xp2_p_FD__dxp1_ana = dD_dxp1_d_FD_xp1 + ddD_ddxp1_xdp2_p_FD;
% d__dD_dxp1_xp2_p_FD__dxp1_ana = permute(d__dD_dxp1_xp2_p_FD__dxp1_ana,[1,3,2]); 

%diff is = 0 if permute [1,3,2], but since we need the transpose of
%d__dD_dxp1_xp2_p_FD__dxp1 in Gamma we need permute [2,3,1] to properly
%compute Gamma
% d__dD_dxp1_xp2_p_FD__dxp1;
% d__dD_dxp1_xp2_p_FD__dxp1 - d__dD_dxp1_xp2_p_FD__dxp1_ana
% d_FD_xp1.'*

%NEW SIMPLER PERMUTATION
d__dD_dxp1_xp2_p_FD__dxp1_ana = permute(d__dD_dxp1_xp2_p_FD__dxp1_ana,[3,1,2]); %need to permute to get right tensor arrangement
for i = 1:length(xp1)
    dGamma_dxp1_a(:,i) = d__dD_dxp1_xp2_p_FD__dxp1_ana(:,:,i)*D_s*(xdp2 + FD);
end 


d__dD_dxp1_xp2_p_FD__dxp1_ana_eval = double(subs(d__dD_dxp1_xp2_p_FD__dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

%OLD MORE COMPLEX PERMUTATION and loop
% d__dD_dxp1_xp2_p_FD__dxp1_ana = permute(d__dD_dxp1_xp2_p_FD__dxp1_ana,[2,3,1]); %need to permute to get right tensor arrangement
% for i = 1:length(xp1)
%     dGamma_dxp1_a(:,i) = squeeze(d__dD_dxp1_xp2_p_FD__dxp1_ana(i,:,:))*D_s*(xdp2 + FD);
% end 

d__D_xdp2_p_FD__dxp1_sym = jacobian(D_s*(xdp2 + FD),xp1);
d__D_xp2_p_FD__dxp1_ana = (dD_dxp1_xp2_p_FD + D_s*d_FD_xp1);

% %compute dGamma_dxp1_b
dGamma_dxp1_b = dD_dxp1_xp2_p_FD.' * d__D_xp2_p_FD__dxp1_ana;

d_Gamma_dxp1_ana = 2*(1/k_num)*eye(length(xp1)) *(dGamma_dxp1_a + dGamma_dxp1_b);
d_Gamma_dxp1_sym;

d_Gamma_dxp1_ana_eval = double(subs(d_Gamma_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_Gamma_dxp1_sym_eval = double(subs(d_Gamma_dxp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d_Gamma_dxp1_ana_eval - d_Gamma_dxp1_sym_eval

%% Verify anayltical NMT_b is correct

%test NMT_b analytical is correct
% NMT_b_ana = sym(zeros(length(NMT_b),1));

NMT_b_M = [zeros(NB,1);2*k_num*DTD_inv*(xdp1-xp2)];
NMT_b_Gamma = [Gamma; zeros(NB,1)];
NMT_b_alpha = [(1/k_num)*eye(length(xp1)) * alpha1; DTD_inv *alpha2];

NMT_b_ana = NMT_b_alpha - NMT_b_M + NMT_b_Gamma;

NMT_b_alpha_ana_eval = double(subs(NMT_b_alpha,[k_s; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));
NMT_b_Gamma_ana_eval = double(subs(NMT_b_Gamma,[k_s; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));
NMT_b_M_ana_eval = double(subs(NMT_b_M,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

NMT_b_sym_eval = double(subs(NMT_b,[k_s; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));
NMT_b_ana_eval = double(subs(NMT_b_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

NMT_b_err = NMT_b_ana_eval - NMT_b_sym_eval

%% Verify and Compute the whole dNMT_b_xp1

dDTDinv_dxp1_alpha2 = sym(zeros([NB,NB]));
DTDinv_dalpha2_dxp1 = sym(zeros([NB,NB]));

dNMT_b_dxp1_sym_alph = jacobian(NMT_b_alpha,xp1);


dNMT_b_dxp1_sym = jacobian(NMT_b, x_s(1:NB));
dNMT_b_dxp1_ana = sym(zeros(length(NMT_b),length(xp1)));
dNMT_b_dxp1_ana_alph = sym(zeros(length(NMT_b),length(xp1)));
dNMT_b_dxp1_ana_M = sym(zeros(length(NMT_b),length(xp1)));
dNMT_b_dxp1_ana_Gamma = sym(zeros(length(NMT_b),length(xp1)));

%alpha parts
dNMT_b_dxp1_ana_alph(1:NB,:) = (1/k_num)*eye(length(xp1)) * d_alpha1_dxp1_ana;

for i = 1:length(xp1)
    dDTDinv_dxp1_alpha2(:,i) = dDTDinv_dxp1_ana(:,:,i)*alpha2;
end 

dNMT_b_dxp1_ana_alph(NB+1:2*NB,:) = dDTDinv_dxp1_alpha2 + DTD_inv*d_alpha2_dxp1_ana;

dNMT_b_dxp1_sym_alph_eval = double(subs(dNMT_b_dxp1_sym_alph,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_b_dxp1_ana_alph_eval = double(subs(dNMT_b_dxp1_ana_alph,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dNMT_b_dxp1_sym_alph_eval - dNMT_b_dxp1_ana_alph_eval

%M part
dNMT_b_dxp1_sym_M = jacobian(NMT_b_M,xp1);

for i = 1:length(xp1)
    dNMT_b_dxp1_ana_M(NB+1:2*NB,i) = 2 * k_num * dDTDinv_dxp1_ana(:,:,i) * (xdp1 - xp2);
end

dNMT_b_dxp1_sym_M_eval = double(subs(dNMT_b_dxp1_sym_M,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_b_dxp1_ana_M_eval = double(subs(dNMT_b_dxp1_ana_M,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dNMT_b_dxp1_sym_M_eval - dNMT_b_dxp1_ana_M_eval

%Gamma part
dNMT_b_dxp1_ana_Gamma(1:NB,:) = d_Gamma_dxp1_ana;

dNMT_b_dxp1_ana = dNMT_b_dxp1_ana_alph - dNMT_b_dxp1_ana_M + dNMT_b_dxp1_ana_Gamma;

dNMT_b_dxp1_sym_eval = double(subs(dNMT_b_dxp1_sym,[k_s; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_b_dxp1_ana_eval = double(subs(dNMT_b_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dNMT_b_dxp1_err = dNMT_b_dxp1_sym_eval - dNMT_b_dxp1_ana_eval


%% Compute dNMT_b_dxp2 Gamma terms

d_Gamma_dxp2_sym = jacobian(Gamma, xp2);
dD_dxp1_dFD_xp2 = sym(zeros(NB,NB,NB));
dGamma_dxp2_a = sym(zeros(NB,NB));

I = eye(length(xp1_n));
for i = 1:length(xp1)
    dD_dxp1_dFD_xp2(:,:,i) = dD_dq(:,:,i)*(d_FD_xp2);
end

dD_dxp1_dFD_xp2 = permute(dD_dxp1_dFD_xp2,[3,1,2]); %tensor transpose needed to correctly do the multiplication

for i = 1:length(xp1)
    dGamma_dxp2_a(:,i) = squeeze(dD_dxp1_dFD_xp2(:,:,i))*D_s*(xdp2 + FD);
end 

d__D_xdp2_p_FD__dxp2_sym = jacobian(D_s*(xdp2 + FD),xp2);
d__D_xdp2_p_FD__dxp2_ana = D_s*(d_FD_xp2);

dGamma_dxp2_b = dD_dxp1_xp2_p_FD.' * D_s*(d_FD_xp2);

d_Gamma_dxp2_ana = 2*(1/k_num)*eye(length(xp1))*(dGamma_dxp2_a + dGamma_dxp2_b);

d_Gamma_dxp2_ana_eval = double(subs(d_Gamma_dxp2_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_Gamma_dxp2_sym_eval = double(subs(d_Gamma_dxp2_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d_Gamma_dxp2_ana_eval - d_Gamma_dxp2_sym_eval

%% COMPUTE dNMT_b_dxp2 alpha terms (Need FD derivatives)

d_alpha1_dxp2_sym = jacobian(alpha1, xp2);
d_alpha2_dxp2_sym = jacobian(alpha2, xp2);

d2_FD_xp2_xp2 = sym(zeros([NB,NB,NB]));
d2_FD_xp1_xp2 = sym(zeros([NB,NB,NB]));
d_alpha1_xp2_a = sym(zeros([NB,NB]));
d_alpha2_xp2_a = sym(zeros([NB,NB]));

for i = 1:length(xp1)
    d2_FD_xp1_xp2(:,:,i) = diff(d_FD_xp1.',xp2(i));
    d2_FD_xp2_xp2(:,:,i) = diff(d_FD_xp2.',xp2(i)); 
    d_alpha1_xp2_a(:,i) = d2_FD_xp1_xp2(:,:,i) * D_2C_p_2D_xdp2;
    d_alpha2_xp2_a(:,i) = d2_FD_xp2_xp2(:,:,i) * D_2C_p_2D_xdp2;

end

d_alpha1_xp2_b = d_FD_xp1.'*2*D_s*dC_dxp2;
d_alpha2_xp2_b = d_FD_xp2.'*2*D_s*dC_dxp2;

d_alpha1_dxp2_ana = d_alpha1_xp2_a + d_alpha1_xp2_b;
d_alpha2_dxp2_ana = d_alpha2_xp2_a + d_alpha2_xp2_b;

d_alpha1_dxp2_ana_eval = double(subs(d_alpha1_dxp2_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_alpha1_dxp2_sym_eval = double(subs(d_alpha1_dxp2_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d_alpha2_dxp2_ana_eval = double(subs(d_alpha2_dxp2_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_alpha2_dxp2_sym_eval = double(subs(d_alpha2_dxp2_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d_alpha1_dxp2_ana_eval - d_alpha1_dxp2_sym_eval
d_alpha2_dxp2_ana_eval - d_alpha2_dxp2_sym_eval

%% Verify and compute all FD and ID double derivs
d2_FD_xp1_xp2_eval = double(subs(d2_FD_xp1_xp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d2_FD_xp2_xp1_eval = double(subs(d2_FD_xp2_xp1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d2_FD_xp1_xp1_eval = double(subs(d2_FD_xp1_xp1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d2_FD_xp2_xp2_eval = double(subs(d2_FD_xp2_xp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d_FD_xp1_eval = double(subs(d_FD_xp1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

d2_ID_xp1_xp1_eval = double(subs(d2_ID_xp1_xp1,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d2_ID_xp1_xp2_eval = double(subs(d2_ID_xp1_xp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
d2_ID_xp2_xp2_eval = double(subs(d2_ID_xp2_xp2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));



%% Verify and Compute the whole dNMT_b_xp2

dNMT_b_dxp2_sym = jacobian(NMT_b, xp2);

dNMT_b_dxp2_ana_alph = sym(zeros(length(NMT_b),length(xp2)));
dNMT_b_dxp2_ana_Gamma = sym(zeros(length(NMT_b),length(xp2)));

%alpha parts
dNMT_b_dxp2_ana_alph(1:NB,:) = (1/k_num)*eye(length(xp1)) * d_alpha1_dxp2_ana;
dNMT_b_dxp2_ana_alph(NB+1:2*NB,:) = DTD_inv * d_alpha2_dxp2_ana;

%Gamma parts
dNMT_b_dxp2_ana_Gamma(1:NB,:) = d_Gamma_dxp2_ana;

%M parts
dNMT_b_dxp2_ana_M = sym(zeros(length(NMT_b),length(xp2)));
dNMT_b_dxp2_ana_M(NB+1:2*NB,:) = 2*k_num*DTD_inv * -eye(length(xp2));

dNMT_b_dxp2_ana = dNMT_b_dxp2_ana_alph - dNMT_b_dxp2_ana_M + dNMT_b_dxp2_ana_Gamma;

dNMT_b_dxp2_sym_eval = double(subs(dNMT_b_dxp2_sym,[k_s; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_b_dxp2_ana_eval = double(subs(dNMT_b_dxp2_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dNMT_b_dxp2_sym_eval - dNMT_b_dxp2_ana_eval

%% Verifying the entire dNMT_dxp1 and dNMT_dxp2

dNMT_dxp1_sym = NMT_jac_x(:,1:NB);
dNMT_dxp2_sym = NMT_jac_x(:,NB+1:2*NB);

dNMT_dxp1_ana = dNMT_a_dxp1_ana - dNMT_b_dxp1_ana;
dNMT_dxp2_ana = dNMT_a_dxp2_ana - dNMT_b_dxp2_ana;

dNMT_dxp1_sym_eval = double(subs(dNMT_dxp1_sym,[k_s; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_dxp1_ana_eval = double(subs(dNMT_dxp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dNMT_dxp2_sym_eval = double(subs(dNMT_dxp2_sym,[k_s; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_dxp2_ana_eval = double(subs(dNMT_dxp2_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));


dNMT_dxp1_err = dNMT_dxp1_sym_eval - dNMT_dxp1_ana_eval
dNMT_dxp2_err = dNMT_dxp2_sym_eval - dNMT_dxp2_ana_eval

%% Compute dNMT_dxdp1

dNMT_dxdp1_sym = NMT_jac_xd(:,1:NB);

dgamma_dxdp1_sym = jacobian(gamma, xdp1);
dD_dq_D_xdp2_p_C = sym(zeros([NB,NB]));
dD_dq_xdp2 = sym(zeros([NB,NB]));

D_xdp2_p_C = (D_s*xdp2 + C_s);

for i = 1:length(x_s(1:NB))
    dD_dq_D_xdp2_p_C(:,i) = dD_dq(:,:,i)*D_xdp2_p_C;
    dD_dq_xdp2(:,i) = dD_dq(:,:,i)*xdp2;
end 


dgamma_dxdp1_ana = dD_dq_D_xdp2_p_C + D_s*(dD_dq_xdp2 + dC_dxp1);

dgamma_dxdp1_sym_eval = double(subs(dgamma_dxdp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dgamma_dxdp1_ana_eval = double(subs(dgamma_dxdp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dgamma_dxdp1_sym_eval - dgamma_dxdp1_ana_eval

dNMT_dxdp1_gamma = [zeros(NB); 2*DTD_inv * dgamma_dxdp1_ana];
dNMT_dxdp1_M = [zeros(NB); 2*k_num*DTD_inv*eye(NB)];

dNMT_dxdp1_ana = dNMT_dxdp1_gamma + dNMT_dxdp1_M;

dNMT_dxdp1_sym_eval = double(subs(dNMT_dxdp1_sym,[k_s; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_dxdp1_ana_eval = double(subs(dNMT_dxdp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));


dNMT_dxdp1_sym_eval - dNMT_dxdp1_ana_eval

%% Compute dNMT_dxdp2

dNMT_dxdp2_sym = NMT_jac_xd(:,NB+1:2*NB);
dNMT_dxdp2_alpha_ana = sym(zeros([2*NB,NB]));
dNMT_dxdp2_Gamma_ana = sym(zeros([2*NB,NB]));

%gamma terms
dgamma_dxdp2_sym = jacobian(gamma, xdp2);
dgamma_dxdp2_ana = D_dot*D_s + D_s * (D_dot + dC_dxp2);

dgamma_dxdp2_sym_eval = double(subs(dgamma_dxdp2_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dgamma_dxdp2_ana_eval = double(subs(dgamma_dxdp2_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dgamma_dxdp2_sym_eval - dgamma_dxdp2_ana_eval

%alpha
dNMT_dxdp2_alpha_sym = jacobian(NMT_b_alpha,xdp2);

dNMT_dxdp2_alpha_ana(1:NB,:) = (1/k_num)*eye(length(xp1)) * d_FD_xp1.' * 2*D_s.' * D_s; 
dNMT_dxdp2_alpha_ana(NB+1:2*NB,:) = DTD_inv * d_FD_xp2.' * 2*D_s.' * D_s; 

dNMT_dxdp2_alpha_sym_eval = double(subs(dNMT_dxdp2_alpha_sym,[k_s; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_dxdp2_alpha_ana_eval = double(subs(dNMT_dxdp2_alpha_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dNMT_dxdp2_alpha_sym_eval - dNMT_dxdp2_alpha_ana_eval

dNMT_dxdp2_gamma = [-2*eye(NB); 2*DTD_inv*dgamma_dxdp2_ana];


%Gamma Term
dD_dxp1_I = sym(zeros([NB,NB,NB]));
dGamma_dxdp2_a = sym(zeros([NB,NB]));
dNMT_dxdp2_Gamma_sym = jacobian([Gamma;zeros(NB,1)],xdp2);

for i = 1:length(xp1)
    dD_dxp1_I(:,:,i) = dD_dq(:,:,i) * I;
end

dD_dxp1_I = permute(dD_dxp1_I,[3,1,2]); %tensor transpose needed to correctly do the multiplication

for i = 1:length(xp1)
    dGamma_dxdp2_a(:,i) = squeeze(dD_dxp1_I(:,:,i))*D_s*(xdp2 + FD);
end 

dNMT_dxdp2_Gamma_ana(1:NB,:) = 2*(1/k_num) * (eye(length(xp1))) * (dGamma_dxdp2_a + dD_dxp1_xp2_p_FD.'*D_s*I);

dNMT_dxdp2_Gamma_ana_eval = double(subs(dNMT_dxdp2_Gamma_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_dxdp2_Gamma_sym_eval = double(subs(dNMT_dxdp2_Gamma_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dNMT_dxdp2_Gamma_ana_eval - dNMT_dxdp2_Gamma_sym_eval


%Computing thhe whole dNMT_dxp2
dNMT_dxdp2_ana = dNMT_dxdp2_gamma - dNMT_dxdp2_alpha_ana - dNMT_dxdp2_Gamma_ana;

dNMT_dxdp2_sym_eval = double(subs(dNMT_dxdp2_sym,[k_s; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_dxdp2_ana_eval = double(subs(dNMT_dxdp2_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dNMT_dxdp2_sym_eval - dNMT_dxdp2_ana_eval

%% Compute dNMT_dxddp1

dNMT_dxddp1_sym = NMT_jac_xdd(:,1:NB);

dNMT_dxddp1_ana = [2*eye(NB); zeros(NB)];

dNMT_dxddp1_ana_eval = double(subs(dNMT_dxddp1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
dNMT_dxddp1_sym_eval = double(subs(dNMT_dxddp1_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dNMT_dxddp1_ana_eval - dNMT_dxddp1_sym_eval

%% Compute dNMT_dxddp2

dNMT_dxddp2_sym = NMT_jac_xdd(:,NB+1:2*NB);
dNMT_dxddp2_sym_eval = double(subs(dNMT_dxddp2_sym,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

dNMT_dxddp2_ana = [zeros(NB); 2*eye(NB)];

dNMT_dxddp2_ana_eval = dNMT_dxddp2_ana;

dNMT_dxddp2_ana_eval - dNMT_dxddp2_sym_eval



% dNMT_dxddp2_ana = 

%% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Debugging numerical jacobian C++
x0 = [-pi/2; 0.0; 0; 0]; % initial angle and velocity at t = -1
xf = [ pi/2; 0.0; 0; 0];
N=5;

%% compute the chebyshev nodes, differentiation matrix, truncated moments, 
%  and cheb poly evaluation on chebnodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D_diff2 = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2_diff2 = D_diff2^2; %% use this to compute the second derivative

%take off parts of differentiation matrix that wont be used for jacobian
%computation
D_ps = D_diff2(2:end-1,2:end-1);
D2_ps = D2_diff2(2:end-1,2:end-1);

init_ps(:,1) = linspace(xf(1),x0(1),N+1);
init_ps(:,2) = linspace(xf(2),x0(2),N+1);
init_ps(2:end-1,2) = pi/2;
init_dps(:,1) = linspace(xf(3),x0(3),N+1);
init_dps(:,2) = linspace(xf(4),x0(4),N+1);
% init_ps = reshape(init_ps_stacked,N+1,NB); % now the initial state for each component is a column vector 
% init_dps = D * init_ps; %% computing the derivative of the initial condition
init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; %% now we've arranged it so that init_aps = [ q1 q2 q1_dot q2_dot ] without the initial conditions
init_aps = init_aps(:);



aps_mat = reshape( init_aps, N-1, NB * 2 );
full_aps_mat = [xf';aps_mat;x0'];
d_aps_full = D_diff2*full_aps_mat;
dd_aps_full = D2_diff2*full_aps_mat;
d_aps = d_aps_full(2:end-1,:);
dd_aps = dd_aps_full(2:end-1,:);

%% Take the aps mats and format them in the right way for C++ check
xp1 = aps_mat(:, 1:NB);
xp2 = aps_mat(:, NB+1:2*NB);
xdp1 = d_aps(:, 1:NB);
xdp2 = d_aps(:, NB+1:2*NB);
xddp1 = dd_aps(:, 1:NB);
xddp2 = dd_aps(:, NB+1:2*NB);

x2 = aps_mat.';
xd2 = d_aps.';
xdd2 = dd_aps.';
K_val = 1e4;

%% Evaluate at point of interest
idx = 3;
dNMT_dxp1_sym_eval2 = double(subs(dNMT_dxp1_sym,[k_s; x_s; xd_s; xdd_s],[K_val; x2(:,idx); xd2(:,idx); xdd2(:,idx)]));
dNMT_dxp2_sym_eval2 = double(subs(dNMT_dxp2_sym,[k_s; x_s; xd_s; xdd_s],[K_val; x2(:,idx); xd2(:,idx); xdd2(:,idx)]));
dNMT_dxdp1_sym_eval2 = double(subs(dNMT_dxdp1_sym,[k_s; x_s; xd_s; xdd_s],[K_val; x2(:,idx); xd2(:,idx); xdd2(:,idx)]));
dNMT_dxdp2_sym_eval2 = double(subs(dNMT_dxdp2_sym,[k_s; x_s; xd_s; xdd_s],[K_val; x2(:,idx); xd2(:,idx); xdd2(:,idx)]));
dNMT_dxddp1_sym_eval2 = double(subs(dNMT_dxddp1_sym,[k_s; x_s; xd_s; xdd_s],[K_val; x2(:,idx); xd2(:,idx); xdd2(:,idx)]));
dNMT_dxddp2_sym_eval2 = double(subs(dNMT_dxddp2_sym,[k_s; x_s; xd_s; xdd_s],[K_val; x2(:,idx); xd2(:,idx); xdd2(:,idx)]));

% dNMT_dxdp2_sym_eval = double(subs(dNMT_dxdp2_sym,[k_s; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));


%% Building large jacobian matrix
init_ps_temp = init_ps(2:end-1,:);
init_dps_temp = init_dps(2:end-1,:);
init_ps = init_ps_temp(:);
init_dps = init_dps_temp(:);

jac_ps_p1 = sym(zeros(N-1,length(init_ps)));
jac_ps_p2 = sym(zeros(N-1,length(init_dps)));
jac_dps_p1 = sym(zeros(N-1,length(init_ps)));
jac_dps_p2 = sym(zeros(N-1,length(init_dps)));
jac_ddps_p1 = sym(zeros(N-1,length(init_ps)));
jac_ddps_p2 = sym(zeros(N-1,length(init_dps)));

d_aps_vec = d_aps(:);
dd_aps_vec = dd_aps(:);

% jac_ps_p1 = jacobian(init_ps,init_ps)
% jac_ps_p2 = jacobian(init_dps,init_dps)
% jac_dps_p1 = jacobian(d_aps_vec(1:NB*(N-1)),init_ps)
% jac_dps_p2 = jacobian(d_aps_vec((NB*(N-1) + 1):(2*NB*(N-1))),init_dps)
% jac_ddps_p1 = jacobian(dd_aps_vec(1:NB*(N-1)),init_ps)
% jac_ddps_p2 = jacobian(dd_aps_vec((NB*(N-1) + 1):(2*NB*(N-1))),init_dps)

midpoint = length(d_aps_vec)/2;
d_aps_vec_p1 = d_aps_vec(1:midpoint);
d_aps_vec_p2 = d_aps_vec(midpoint+1:2*midpoint);
dd_aps_vec_p1 = dd_aps_vec(1:midpoint);
dd_aps_vec_p2 = dd_aps_vec(midpoint+1:2*midpoint);

for ii = 1:NB
    jac_ps_p1 = repmat(eye(length(D_ps)), [1,2]);
    jac_ps_p2 = repmat(eye(length(D_ps)), [1,2]);
    jac_dps_p1 = repmat(D_ps, [1,2]);
    jac_dps_p2 = repmat(D_ps, [1,2]);
    jac_ddps_p1 = repmat(D2_ps, [1,2]);
    jac_ddps_p2 = repmat(D2_ps, [1,2]);
end

jac_aps = repmat([jac_ps_p1,jac_ps_p2],[2*NB,1]);
jac_daps = repmat([jac_dps_p1,jac_dps_p2],[2*NB,1]);
jac_ddaps = repmat([jac_ddps_p1,jac_ddps_p2],[2*NB,1]);


% jac_daps1 = jacobian(d_aps_vec,aps_reshape_vec)
% jac_ddaps1 = jacobian(dd_aps_vec,aps_reshape_vec)

jac_ana = sym(zeros(2*NB*(N-1)));

NMT_jac_x_eval = zeros(size(NMT_jac_x));
NMT_jac_xd_eval = zeros(size(NMT_jac_xd));
NMT_jac_xdd_eval = zeros(size(NMT_jac_xd));

for i = 1:(2*NB*(N-1))
    for j = 1:(2*NB*(N-1))
        % fprintf("(%i, %i)",i,j);
        NMT_idx = floor((i-1)/(N-1)) + 1;
        x_idx = floor((j-1)/(N-1)) + 1;
        ps_idx = mod(i-1,(N-1)) + 1;
        NMT_jac_x_eval(i,j) = double(subs(NMT_jac_x(NMT_idx,x_idx),[k_s; x_s;xd_s;xdd_s],[K_val; aps_mat(ps_idx,:)';d_aps(ps_idx, :)';dd_aps(ps_idx, :)']));
        NMT_jac_xd_eval(i,j) = double(subs(NMT_jac_xd(NMT_idx,x_idx),[k_s; x_s;xd_s;xdd_s],[K_val; aps_mat(ps_idx,:)';d_aps(ps_idx, :)';dd_aps(ps_idx, :)']));
        NMT_jac_xdd_eval(i,j) = double(subs(NMT_jac_xdd(NMT_idx,x_idx),[k_s; x_s;xd_s;xdd_s],[K_val; aps_mat(ps_idx,:)';d_aps(ps_idx, :)';dd_aps(ps_idx, :)']));

        jac_ana(i,j) = NMT_jac_x_eval(i,j)*jac_aps(i,j)...
            + NMT_jac_xd_eval(i,j)*jac_daps(i,j) ...
            + NMT_jac_xdd_eval(i,j)*jac_ddaps(i,j) ;
        % d_NMT_x1 = (diff(NMT_val(i),x_ps_shape_vec(j)));
        % d_NMT_xd1 = (diff(NMT_val(i),x_ps_shape_vec(j)));
        % d_NMT_xdd1 = (diff(NMT_val(i),x_ps_shape_vec(j)));
    end
end