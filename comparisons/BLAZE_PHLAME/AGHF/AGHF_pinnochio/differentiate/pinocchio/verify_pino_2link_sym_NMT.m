clc;
addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../spectral/verify_N_pinnochio')
addpath(genpath('../../../new_spectral/'))
import aghf.sym_generated.*

urdf_filename = 'dpend_v6.urdf';

rng(134);
% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% choose Nt random configurations
Nt = 10;

% choose N random configurations
q = rand(model.NB, Nt);
qd = rand(model.NB, Nt);
qdd = rand(model.NB, Nt);
qddd = rand(model.NB, Nt);
k_num = rand(1) * 10;

%extract model info to pass to get_N
NB = model.NB;

%% Compare mass and coriolis matrices to see if URDF model matches symbolic model

[D_matlab,C_matlab] = HandC(model, q(:,1), qd(:,1));

D_sym = D_2link_Ac_cm(1,1,q(:,1));
C_qd = C_2link_Ac_cm(1, 1, q(:,1), qd(:,1))*qd(:,1);
g = G_2link_Ac_cm(1, 1, q(:,1));
C_sym = C_qd+g;

NB = model.NB;
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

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

x = rand(2*NB, Nt);
xd = rand(2*NB, Nt);
xdd = rand(2*NB, Nt);

[NMT, N_pino, M_pino, T_pino, ...
    N_Ginv_d_dt_dL_dxd_pino, N_p2p3p4_pino_pino, ...
    G_inv_dL_dx_pino, ...
    dg1_pino, dg2_pino, dg3_pino,...
    p2_top_pino,...
    p3_top_pino, ...
    p4_top_pino, ...
    p2_bot_N_pino, ...
    p4_bot_N_pino,...
    G_pino, ...
    G_inv_pino] = get_NMT_pino(urdf_filename, x, xd, xdd, k_num, NB, ...
    jtype, Xtree, parent, I, transmissionInertia);
% 
% [NMT] = get_NMT_pino(urdf_filename, x, xd, xdd, k_num, NB, ...
%     jtype, Xtree, parent, I, transmissionInertia);

% [L_pino,xd_m_Fd,qdd_pino] = get_L_mex(urdf_filename, x(1 : NB), x(NB+1: 2*NB), xd(1 : NB), xd(NB+1 : 2*NB), k_num);
idx = 10;

Ginv_pL_px_num = double(subs(Ginv_pL_px, [k; x_s; xd_s], [k_num; x(:, idx); xd(:, idx)]) );
% G_inv_dL_dx_pino
% Ginv_pL_px_num
err_Ginv_pL_px_num = norm(G_inv_dL_dx_pino(:, idx) - Ginv_pL_px_num);
fprintf("err Ginv_pL_px_num: %f \n ", err_Ginv_pL_px_num);

% the following two lines make me think the problem is with dgs
% or with the top part of p2p3p4(maybe not because of the magnitude)
abs(G_inv_dL_dx_pino(1, idx) - Ginv_pL_px_num(1))
abs(G_inv_dL_dx_pino(2, idx) - Ginv_pL_px_num(2))
abs(G_inv_dL_dx_pino(3, idx ) - Ginv_pL_px_num(3))
abs(G_inv_dL_dx_pino(4, idx) - Ginv_pL_px_num(4))
%% Validating dgs
dg1_recon2 = sym(zeros(2*NB,1));
% compute dg1
for i = 1:length(x_s(1:2))
    dD_dq = diff(D_s, x_s(i));
    dg1_recon2(i) = xd_s(3:4).'*(dD_dq*D_s + D_s*dD_dq)*xd_s(3:4);
end
dg1_num = double(subs(dg1_recon2, [x_s; xd_s], [x(:, idx); xd(:, idx)]));
err_dg1_full = norm( dg1_num - dg1_pino(:, idx) );
fprintf("err dg1: %f \n", err_dg1_full)

%% Compute dg2
dq2_recon = sym(zeros(2*NB,1));
%better way to compute dg2
for i = 1:length(x_s(1:2))
    dD_dq = diff(D_s,x_s(i));
    dq2_recon(i) = Fd(3:4).'*(dD_dq*D_s + D_s*dD_dq)*Fd(3:4);
end
dg2_num = double(subs(dq2_recon, [x_s; xd_s], [x(:, idx); xd(:, idx)]));
err_dg2 = norm( dg2_num - dg2_pino(:, idx) );
fprintf("err dg2: %f \n", err_dg2)

%% Compute dg3
dq3_recon = sym(zeros(2*NB,1));
for i = 1:length(x_s(1:2))
    dD_dq = diff(D_s,x_s(i));
    dq3_recon(i) = -2*Fd(3:4).'*(dD_dq*D_s + D_s*dD_dq)*xd_s(3:4);
end
dg3_num = double(subs(dq3_recon, [x_s; xd_s], [x(:, idx); xd(:, idx)]));
err_dg3 = norm( dg3_num - dg3_pino(:, idx) );
fprintf("err dg3: %f \n", err_dg3)

%% Validating part top of N_p2p3p4

dFd_dx = jacobian(Fd,x_s);
%P2
p2 = G\(dFd_dx.'*G*Fd);
p2_num = double(subs(p2, [k; x_s], [k_num; x(:, idx)]));

p3 = G\(dFd_dx.'*G.'*Fd);
p3_num = double(subs(p3, [k; x_s], [k_num; x(:, idx)]));

p4 = - 2 * G_inv * dFd_dx.' * G * xd_s;
p4_num = double(subs(p4, [k; x_s; xd_s], [k_num; x(:, idx); xd(:, idx)]));

fprintf("err p2 top: %f \n", norm( p2_num(1:2) - p2_top_pino(:, idx) ));
fprintf("err p3 top: %f \n", norm( p3_num(1:2) - p3_top_pino(:, idx) ));
fprintf("err p4 top: %f \n", norm( p4_num(1:2) - p4_top_pino(:, idx) ));

%% verify full dgs
%Compute dg1_analytically
dg1_term_full = xd_s'*G*xd_s;
dg1_full = jacobian(dg1_term_full,x_s).';
dg1_full_n = double(subs(dg1_full, [x_s; xd_s], [x(:, idx); xd(:, idx)]));

err_dg1_full = norm( dg1_full_n - dg1_pino(:, idx) );
fprintf("err dg1_full: %f \n", err_dg1_full)

Ginv_n = subs(G_inv,[k;x_s],[k_num;x(:, idx)]);

%% Compute dg_2 analytically
Fd_G_Fd_term = Fd.'*G*Fd;
dFd_G_Fd_dx = G_inv*jacobian(Fd_G_Fd_term,x_s).';
dFd_G_Fd_dx_n = double(subs(dFd_G_Fd_dx, [k; x_s; xd_s], [k_num; x(:, idx); xd(:, idx)]));

err_FdGFd = norm( dFd_G_Fd_dx_n - ( p2_num + Ginv_n*dg2_pino(:, idx) + p3_num ) );
fprintf("err FdGFd: %f \n", err_FdGFd)

%% Compute dg_3 analytically
Fd_G_xd_term = -2*Fd.'*G*xd_s;
dFd_G_xd_dx =  G_inv*jacobian(Fd_G_xd_term,x_s).';

dFd_G_xd_dx_n = double(subs(dFd_G_xd_dx, [k; x_s; xd_s], [k_num; x(:, idx); xd(:, idx)]));

err_FdGxd = norm( dFd_G_xd_dx_n - (p4_num + Ginv_n*dg3_pino(:, idx)) );
fprintf("err FdGxd: %f \n", err_FdGxd)

%% validating p's bot that correspond to N

p2_bot_num_N = double(subs(p2(3:4), [k; x_s], [0; x(:, idx)]));
p4_bot_num_N = double(subs(p4(3:4), [k; x_s; xd_s], [0; x(:, idx); xd(:, idx)]));
fprintf("err p2 bot N %f \n", norm(p2_bot_num_N - p2_bot_N_pino(:, idx)));
fprintf("err p4 bot N %f \n", norm(p4_bot_num_N - p4_bot_N_pino(:, idx)));

%% Make M symbolically

M_sym = -( 2 * k * ( (D_s * D_s)^-1 ) * x_s(NB+1 : 2 * NB) ...
        - 2 * k * ( (D_s * D_s)^-1 ) * xd_s(1 : NB) );
M_num = double( subs(M_sym, [k; x_s; xd_s], [k_num; x(:, idx); xd(:, idx)]) );
fprintf("err M bot %f \n", norm(M_num - M_pino(3:4, idx)))

% 
% G_inv_dL_dx_ana_v2 = ...
%     G_inv( dg1_num + dg2_num + dg3_num )

%% make the whole RHS symbollically
temp_jac = jacobian(L, xd_s).';
temp_jac = subs(temp_jac, [x_s; xd_s], [X_t; Xd_t]);
d_dt_dL_dxd_t = diff(temp_jac, t); % this line was missing
dt_dL_dxdot  = subs(d_dt_dL_dxd_t, diff_vars, new_vars);
Ginv_dt_dL_dxdot = G_inv * dt_dL_dxdot;
rhs_sym = G_inv * dt_dL_dxdot - G_inv * pL_px;

Ginv_dt_dL_dxdot_sym = double(subs(Ginv_dt_dL_dxdot, [k; x_s; xd_s; xdd_s], ...
    [k_num; x(:, idx); xd(:, idx); xdd(:, idx)]) );
rhs_num = double( subs(rhs_sym, [k; x_s; xd_s; xdd_s], [k_num; x(:, idx); xd(:, idx); xdd(:, idx)]) );

fprintf("err AGHF_RHS: %f \n", norm(rhs_num - NMT(:, idx)))














