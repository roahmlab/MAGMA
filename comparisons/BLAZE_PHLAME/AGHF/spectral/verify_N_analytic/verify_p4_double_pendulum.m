clear all; clc; close all;

NB = 2;
Nact = 2;
m_v = 1;
l_v = 1;
% syms m_v 'real'
% syms l_v 'real'

q_s = sym('q_s', [NB, 1], 'real');
qd_s = sym('qd_s', [NB, 1], 'real');
qdd_s = sym('qdd_s', [NB, 1], 'real');
qddd_s = sym('qddd_s', [NB, 1], 'real');

D_func = @(q) mass_func_2p(m_v, l_v, q);
Ce_func = @(q, qd) cor_func_2p(m_v, l_v, q, qd);
G_func = @(q) gravity_func_2p(m_v, l_v, q);

D_s = D_func(q_s);
Ce_s = Ce_func(q_s, qd_s);
G_s = G_func(q_s);
C_s = Ce_s * qd_s + G_s;
C_func = matlabFunction(C_s, "Vars", {q_s, qd_s, qdd_s, qddd_s});