% Obtaining M and N symbolically for the augmented aghf
% dx(t, s) / dt = k * M (x, xdot) + N(x, xdot)
clear all;
close all;
clc;

% First we get the symbolics
mass_fn = "D_1link_Ac_sg";
cor_fn = "C_1link_Ac_sg";
gravity_fn = "G_1link_Ac_sg";
Nact = 1;
NB = 1;

u = sym('u', [Nact, 1], 'real');
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
syms k m l real;

mass_func = str2func(string(mass_fn));
cor_func = str2func(string(cor_fn));
gravity_func = str2func(string(gravity_fn));

M = mass_func(m, l, q);
C = cor_func(m, l, q, qd);
g = gravity_func(m, l, q);

% qdd = M \ (u - C * qd - g);
% F_d = [qd; qdd];

x = [q; qd];
xd = sym('xd', [2*NB, 1], 'real');
% xd = [qd; ]

F_bar_inv = blkdiag(eye(NB), M);
D = diag([k * ones(2*NB - Nact, 1); ones(Nact, 1)]);
G = F_bar_inv * D * F_bar_inv;
D_inv = simplify(inv(M));

F_d = [qd; -D_inv * (C * qd + g)];
% xd = 
L = (xd - F_d)' * G * (xd - F_d) * 0.5;

pL_px = sym('pL_px', [2*NB, 1], 'real');
pL_pxd = sym('pL_pxd', [2*NB, 1], 'real');
for ii = 1 : 2 * NB
    pL_px(ii) = diff(L, x(ii));
    pL_pxd(ii) = diff(L, xd(ii));
end
pL_px = simplify(pL_px);
pL_pxd = simplify(pL_pxd);

% I am assuming certain things
% dx(t, s) / ds = d/dt (G(x) * (xdot - Fd(x))  - pL / px
% we want to set (G(x) * (xdot - Fd(x)) = 0 and thus we'll ignore the 
% d/dt before that term.
% Thus, we are making the separationg over
% G(x) * (xdot - Fd(x)  - pL / px = pL/pxd - pL/px
part = simplify(pL_pxd - pL_px);

part_k = jacobian(part, k);
part_not_k = simplify(part - k*part_k);

% make the functions
M_func = matlabFunction(part_k, "Vars", {l, m, q, qd, xd});
N_func = matlabFunction(part_not_k, "Vars", {l, m, q, qd, xd});
part_func = matlabFunction(part, "Vars", {k, l, m, q, qd, xd} );

% doing it using the p1, p2 idea
p1 = pL_pxd;
p2 = -pL_px;
% for p1
p1_k = jacobian(p1, k);
p1_not_k = simplify(p1 - k * p1_k);
% for p2
p2_k = jacobian(p2, k);
p2_not_k = simplify(p2 - k * p2_k);

M_func_v2 = matlabFunction([p1_k; p2_k], "Vars", {l, m, q, qd, xd} );
N_func_v2 = matlabFunction([p1_not_k; p2_not_k], "Vars", {l, m, q, qd, xd});

pL_pxd_func = matlabFunction(pL_pxd, "Vars", {k, l, m, q, qd, xd});
pL_px_func = matlabFunction(pL_px, "Vars", {k, l, m, q, qd, xd});
%%
simplify(G * (xd - F_d))
pL_pxd
%% make sure things cancel out with feasible dynamics
q_v = rand(NB, 1);
qd_v = rand(NB, 1);
u_v = 2 * rand(Nact, 1);
x_v = [q_v; qd_v];
mass = 1;
l = 1;

M_value = mass_func(mass, l, q_v);
C_value = cor_func(mass, l, q_v, qd_v) * qd_v;
g_value = gravity_func(mass, l, q_v);
qdd_v = M_value \ (- C_value - g_value);
% F_d = [qd; -D_inv * (C * qd + g)];
F_d_v = [qd_v; qdd_v];
xd_value = [qd_v; qdd_v];

clc
% M_func(l, mass, q_v, qd_v, xd_value)
% N_func(l, mass, q_v, qd_v, xd_value)
% part_func(1, l, mass, q_v, qd_v, xd_value)
M_func_v2(l, mass, q_v, qd_v, xd_value)
N_func_v2(l, mass, q_v, qd_v, xd_value)
% clc
% pL_pxd_func(1, l, mass, q_v, qd_v, xd_value)
% pL_px_func(1, l, mass, q_v, qd_v, xd_value)































