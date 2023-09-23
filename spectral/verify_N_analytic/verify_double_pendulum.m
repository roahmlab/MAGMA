clear all;
close all;
clc;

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
C_e_func = @(q, qd) cor_func_2p(m_v, l_v, q, qd);
G_func = @(q) gravity_func_2p(m_v, l_v, q);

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
N_sym = simplify(N_sym, 'Steps', 100);
N_func_2p_analytic = matlabFunction(N_sym, "Vars", {q_s(1), q_s(2), qd_s(1), qd_s(2), ...
    qdd_s(1), qdd_s(2), qddd_s(1), qddd_s(2)});

% matlabFunction(N_sym, "Vars", {q_s(1), q_s(2), qd_s(1), qd_s(2), ...
%     qdd_s(1), qdd_s(2), qddd_s(1), qddd_s(2)}, "File", "N_func_2p_analytic.m");
%% generate random values and compare
N_values = 1e1;
q1_vec = rand(N_values, 1);
q2_vec = rand(N_values, 1);
qd1_vec = rand(N_values, 1);
qd2_vec = rand(N_values, 1);
qdd1_vec = rand(N_values, 1);
qdd2_vec = rand(N_values, 1);
qddd1_vec = rand(N_values, 1);
qddd2_vec = rand(N_values, 1);
diff_vec = zeros(N_values, 1);

for ii = 1 : N_values
    q1 = q1_vec(ii);
    q2 = q2_vec(ii);
    qd1 = qd1_vec(ii);
    qd2 = qd2_vec(ii);
    qdd1 = qdd1_vec(ii);
    qdd2 = qdd2_vec(ii);
    qddd1 = qddd1_vec(ii);
    qddd2 = qddd2_vec(ii);
    res_1 = N_func_2p_analytic(q1,q2,qd1,qd2,qdd1,qdd2,qddd1,qddd2);
    res_2 = N_func_2p_sym(q1,q2,qd1,qd2,qdd1,qdd2,qddd1,qddd2)';
    diff_vec(ii, 1) = norm(res_1-res_2);
end
res_1
res_2
mean(diff_vec)
% N_func_2p_sym(q1,q2,qd1,qd2,qdd1,qdd2,qddd1,qddd2)



















