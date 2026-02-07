clear all;
close all;
clc;

NB = 1;
Nact = 1;
m_v = 1;
l_v = 1;
% syms m_v 'real'
% syms l_v 'real'



q_s = sym('q_s', [NB, 1], 'real');
qd_s = sym('qd_s', [NB, 1], 'real');
qdd_s = sym('qdd_s', [NB, 1], 'real');
qddd_s = sym('qddd_s', [NB, 1], 'real');

D_func = @(q) mass_func_1p(m_v, l_v, q);
C_e_func = @(q, qd) cor_func_1p(m_v, l_v, q, qd);
G_func = @(q) gravity_func_1p(m_v, l_v, q);

D_qd = D_func(q_s) * qd_s;
p_Dqd_pq_sym = jacobian(D_qd, q_s);
p_Dqd_pq_func = matlabFunction(p_Dqd_pq_sym, "Vars", {q_s, qd_s});

Ce_qd = C_e_func(q_s, qd_s) * qd_s;
p_Ce_qd_pq_sym = jacobian(Ce_qd, q_s);
p_Ce_qd_pq_func = matlabFunction(p_Ce_qd_pq_sym, "Vars", {q_s, qd_s});

p_Ce_qd_pqd_sym = jacobian(Ce_qd, qd_s);
p_Ce_qd_pqd_func = matlabFunction(p_Ce_qd_pqd_sym, "Vars", {q_s, qd_s});

G_sym = G_func(q_s);
p_G_pq_sym = jacobian(G_sym, q_s);
p_G_pq_func = matlabFunction(p_G_pq_sym, "Vars", {q_s});

D_inv_sym = inv(D_func(q_s));
D_inv_qd_sym = D_inv_sym * qd_s;
p_D_inv_qd_pq_sym = jacobian(D_inv_qd_sym, q_s);
p_D_inv_qd_pq_func = matlabFunction(p_D_inv_qd_pq_sym, "Vars", {q_s, qd_s});

[N_sym] = N_analytic(D_func, C_e_func, G_func, ...
    p_Dqd_pq_func, ...
    p_Ce_qd_pq_func, ...
    p_Ce_qd_pqd_func, ...
    p_G_pq_func, ...
    p_D_inv_qd_pq_func, ...
    q_s, qd_s, qdd_s, qddd_s);


N_sym




