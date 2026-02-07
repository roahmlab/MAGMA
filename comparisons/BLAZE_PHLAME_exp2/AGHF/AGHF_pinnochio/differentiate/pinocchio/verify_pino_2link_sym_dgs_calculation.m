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
Nt = 1;
q = rand(model.NB, Nt);
qd = rand(model.NB, Nt);
qdd = rand(model.NB, Nt);
qddd = rand(model.NB, Nt);
tau = rand(model.NB, Nt);
k_num = rand(1) * 100;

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
[D, dDdq] = getdHdq_crb_coder_mex(NB, jtype, Xtree, parent, I, transmissionInertia, q(:,1), qd(:,1));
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

%% Compute symbolically dg1, dg2, dg3
NB = model.NB;
Nact = 2;
m_v = 1;
l_v = 1;

q_sym = sym('q_s', [model.NB, 1], 'real');
qd_sym = sym('qd_s', [model.NB, 1], 'real');
x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');
xmax_s = sym('x_max', [2*NB, 1], 'real');
u_s = sym('u', [NB, 1], 'real');
ud_s = sym('u_d', [NB, 1], 'real');
udd_s = sym('u_dd', [NB, 1], 'real');

% now we want to compute d/dt of pL_pxd
% for that we will create symbols that are functions of time
syms t 'real';

X_t = sym(zeros(2 * NB, 1));
Xd_t = sym(zeros(2 * NB, 1));
Xdd_t = sym(zeros(2 * NB, 1));
% Make the symbols functions of time
for ii = 1 : 2 * NB
    % Commented a different way to the the same thing
    % eval("syms " + "x" + num2str(ii) + "(t)");
    % eval("syms " + "xd" + num2str(ii) + "(t)");
    % eval("syms " + "xdd" + num2str(ii) + "(t)");
    % X_t(ii) = eval("x" + num2str(ii) + "(t)");
    % Xd_t(ii) = eval("xd" + num2str(ii) + "(t)");
    % Xdd_t(ii) = eval("xdd" + num2str(ii) + "(t)");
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


syms k real
G_diag = blkdiag(diag(k*ones(NB,1)),diag(ones(NB,1)));

% D_sym = D_2link_Ac_cm(1,1,q(:,1))
% C_qd = C_2link_Ac_cm(1, 1, q(:,1), qd(:,1))*qd(:,1);
% g = G_2link_Ac_cm(1, 1, q(:,1));
% C_sym = C_qd+g


% D_func = @(q) mass_func_2p(m_v, l_v, q);
% Ce_func = @(q, qd) cor_func_2p(m_v, l_v, q, qd);
% g_func = @(q) gravity_func_2p(m_v, l_v, q);

D_s = D_2link_Ac_cm(1, 1, x_s(1:NB));
Ce_s = C_2link_Ac_cm(1, 1, x_s(1:NB), x_s(NB+1:2*NB));
g_s = G_2link_Ac_cm(1, 1, x_s(1:NB));
C_s = Ce_s * x_s(NB+1:2*NB) + g_s;

Fd = simplify([x_s((NB+1):end); D_s\(-C_s)]);

F_bar_inv = blkdiag(eye(NB), D_s);
G = F_bar_inv' * G_diag * F_bar_inv;

G_inv = inv(G);
L = (xd_s-Fd).'*G*(xd_s-Fd);
pL_px = jacobian(L,x_s).';
Ginv_pL_px = G_inv * pL_px;

% Computing dg1
dD_dq = diff(D_s, x_s(2));
dg1_recon2 = sym(zeros(2*NB,1));
for i = 1:length(x_s(1:2))
    dD_dq = diff(D_s, x_s(i));
    dg1_recon2(i) = xd_s(3:4).'*(2*dD_dq*D_s)*xd_s(3:4);
end

% Computing dg2
dq2_recon = sym(zeros(2*NB,1));
for i = 1:length(x_s(1:2))
    dD_dq = diff(D_s,x_s(i));
    dq2_recon(i) = Fd(3:4).'*(2*dD_dq*D_s)*Fd(3:4);
end

% Computing dg3
dq3_recon = sym(zeros(2*NB,1));
%better way to compute dg2
for i = 1:length(x_s(1:2))
    dD_dq = diff(D_s,x_s(i));
    dq3_recon(i) = -2*Fd(3:4).'*(2*dD_dq*D_s)*xd_s(3:4);
end


% Symbolic computation of dg1
dg1_func = matlabFunction(dg1_recon2, "Vars", {x_s, xd_s});
dg1_val_sym = dg1_func([q; qd], [qd; qdd]);

% Symbolic computation of dg2
dg2_func = matlabFunction(dq2_recon, "Vars", {x_s, k});
dg2_val_sym = dg2_func([q; qd], k_num);

% Symbolic computation of dg3
dg3_func = matlabFunction(dq3_recon, "Vars", {x_s, xd_s});
dg3_val_sym = dg3_func([q; qd], [qd; qdd]);

% Analytic computation of dg1, dg2, dg3
Fd_val = double( subs(Fd, x_s, {[q; qd]}) );
[H, H_dot, dg1, dg2, dg3] = get_D_Ddot_dgs_crb_coder(model.NB, jtype, Xtree, parent, ...
    I, transmissionInertia, q, qd, qdd, Fd_val);

% Compute errors
err_dg1 = norm( dg1_val_sym - dg1 );
err_dg2 = norm( dg2_val_sym - dg2 );
err_dg3 = norm( dg3_val_sym - dg3 );
fprintf("Error dg1: %f \n", err_dg1);
fprintf("Error dg2: %f \n", err_dg2);
fprintf("Error dg3: %f \n", err_dg3);


















