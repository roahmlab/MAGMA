clc;
clear all;
close all;

% rng(134);

addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../spectral/verify_N_pinnochio')
addpath(genpath('../../../new_spectral/'))
import aghf.sym_generated.*
addpath('../../../AGHF_comparisons/urdfs/pendulums')

% urdf_filename = "pen-2.urdf";
urdf_filename = "dpend_v6.urdf";

urdf_filename = which(urdf_filename);
model = create_model_from_urdf(urdf_filename);

%extract model info to pass to get_N
NB = model.NB;
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);


% choose Nt random configurations
Nt = 1;

% choose N random configurations
x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');
xmax_s = sym('x_max', [2*NB, 1], 'real');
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
pL_px = jacobian(L, x_s).';
Ginv_pL_px = G_inv * pL_px;
pL_pxd = jacobian(L, xd_s).';

%% Verify with actual values
% x = rand(2*NB, 1);
% xd = rand(2*NB, 1);
% xdd = rand(2*NB, 1);
x = [...
    -1.5232026531762847820772321938421;
    -0.000000063239410837495852264567377815779;
    0.001719957553150247651224669098724;
    0.00000027280425656410328426584237064556;
];

xd = [...
    1.5710227294963530209059854314546;
    -0.0000020118121613364257278832626651965;
    -0.0000061453947946819064413587728468169;
    -0.000000043954686126306632832133391769122;
];

xp1 = x(1 : NB);
xp2 = x(NB+1 : 2*NB);
xdp1 = xd(1 : NB);
xdp2 = xd(NB + 1 : 2 * NB);

% [dL_dx, dL_dxd] = AGHF_pdepe_terms(fp_urdf, q, v, xdp1, xdp2, k);
% k_num = rand(1, 1) * 1e3;
k_num = 1e5;

% symbolic_values = {k,  x_s, xd_s, xdd_s};
% numeric_values = {k_num,  x, xd, xdd};
symbolic_values = {k,  x_s, xd_s};
numeric_values = {k_num,  x, xd};

dL_dx_num = replace_and_eval(symbolic_values, numeric_values, pL_px);
dL_dxd_num = replace_and_eval(symbolic_values, numeric_values, pL_pxd);
G_num = replace_and_eval(symbolic_values, numeric_values, G);
D_num = replace_and_eval(symbolic_values, numeric_values, D_s);
C_bar_num = replace_and_eval(symbolic_values, numeric_values, C_s);
Fd_num = replace_and_eval(symbolic_values, numeric_values, Fd);

[dL_dx_ana, dL_dxd_ana, G_ana, D_ana, D_inv_ana, C_bar_ana, Fd_ana] = AGHF_pdepe_terms(urdf_filename, xp1, xp2, xdp1, xdp2, k_num);

err_G = norm(G_ana - G_num);
err_dL_dx = norm(dL_dx_num - dL_dx_ana);
err_dL_dxd = norm(dL_dxd_num - dL_dxd_ana);
err_D = norm(D_ana - D_num);
err_C = norm(C_bar_num - C_bar_ana);
err_Fd = norm(Fd_num - Fd_ana);

fprintf("err_dL_dx: %f \n", err_dL_dx);
fprintf("err_dL_dxd: %f \n", err_dL_dxd);
fprintf("err_G: %f \n", err_G);
fprintf("err_D: %f \n", err_D);
fprintf("err_C: %f \n", err_C);
fprintf("err_Fd: %f \n", err_Fd);

%% Helper function
function value = replace_and_eval(symbolic_values, numeric_values, sym_expr)
    value = sym_expr;
    for ii = 1 : numel(symbolic_values)
        value = subs( value, symbolic_values{ii}, numeric_values{ii});
    end
    value = double(value);
end


















































