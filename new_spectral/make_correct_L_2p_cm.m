clear all; close all; clc;
NB = 2;

x = sym('x',[2*NB,1],'real');
xd = sym('xd',[2*NB,1],'real');
xdd = sym('xdd',[2*NB,1],'real');
k = sym('k', [1, 1], 'real');

D_sym = D_2link_Ac_cm(1,1,x(1:NB));
C_sym = C_2link_Ac_cm(1, 1, x(1:NB), x(NB+1:2*NB));
g_sym = G_2link_Ac_cm(1, 1, x(1:NB));
D_inv_C_sym = D_sym \ (- C_sym*x(NB+1:2*NB) - g_sym);
G = blkdiag(k*eye(NB),eye(NB));

F_d = [x(NB+1:2*NB); D_inv_C_sym];

L = (xd - F_d)' * G * (xd - F_d);

matlabFunction(L, "Vars", {x(1), x(2), x(3), x(4), xd(1), xd(2), xd(3), xd(4), k}, ...
    "File", "L_2p_cm_correct.m")
