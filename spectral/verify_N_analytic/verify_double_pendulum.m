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
p_Dqd_pq_sym = simplify(jacobian(D_qd, q_s))
p_Dqd_pq_func = matlabFunction(p_Dqd_pq_sym, "Vars", {q_s, qd_s});

%% to verify if D_dot' = (D')_dot ==> FALSE

DT_qd = D_func(q_s)' * qd_s;
p_DT_qd_pq_sym = simplify(jacobian(DT_qd, q_s))

%% to evaluate d/dt(D'*D)
%symbolic
DT_D_qd = (D_func(q_s)'*D_func(q_s)) * qd_s;
p_DT_Dqd_pq_sym = simplify(jacobian(DT_D_qd, q_s))
p_DT_Dqd_pq_func = matlabFunction(p_DT_Dqd_pq_sym, "Vars", {q_s, qd_s});

%analytic
p_DT_Dqd_pq_ana = simplify((p_DT_qd_pq_sym'*D_func(q_s))' + D_func(q_s)'*p_Dqd_pq_sym) %THIS WORKS BUT UNCLEAR WHY
% p_DT_Dqd_pq_ana = simplify(p_DT_qd_pq_sym*D_func(q_s) + D_func(q_s)'*p_Dqd_pq_sym)
p_DT_Dqd_pq_ana_func = matlabFunction(p_DT_Dqd_pq_ana, "Vars", {q_s, qd_s});



%%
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

[N_sym, p1_s, p2_s, p3_s, p4_s] = N_analytic(D_func, C_e_func, G_func, ...
    p_Dqd_pq_func, ...
    p_Ce_qd_pq_func, ...
    p_Ce_qd_pqd_func, ...
    p_G_pq_func, ...
    p_D_inv_qd_pq_func, ...
    p_DT_Dqd_pq_func, ...
    q_s, qd_s, qdd_s, qddd_s);
N_sym = simplify(N_sym, 'Steps', 100);

% we will check part by part
[p1_N, p1_N_func, pL_pxd_sym, pL_pxd_func] = ...
    generate_N_parts(@mass_func_2p, @cor_func_2p, @gravity_func_2p);

%%
N_values = 1;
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
    q_v = [q1; q2];
    qd_v = [qd1; qd2];
    qdd_v = [qdd1; qdd2];
    qddd_v = [qddd1; qddd2];

    %% Evaluate smaller subcomponents of N
    p_DT_Dqd_pq_func(q_v,qd_v)
    p_DT_Dqd_pq_ana_func(q_v,qd_v)

    %% Evaluate larger components of N
    [N, p1_analytic, p2, p3, p4, pL_pxd_analytic] = N_analytic(D_func, C_e_func, G_func, ...
        p_Dqd_pq_func, ...
        p_Ce_qd_pq_func, ...
        p_Ce_qd_pqd_func, ...
        p_G_pq_func, ...
        p_D_inv_qd_pq_func, ...
        p_DT_Dqd_pq_func, ...
        q_v, qd_v, qdd_v, qddd_v);
    % pL_pxd_symbolic = pL_pxd_func(q1, q2, qd1, qd2, qdd1, qdd2, qddd1, qddd2);
    p1_symbolic = p1_N_func(q1, q2, qd1, qd2, qdd1, qdd2, qddd1, qddd2);
    

    % p1_N_func = matlabFunction(p1_N, "Vars", {q(1), q(2), qd(1), qd(2), ...
    %     qdd(1), qdd(2), qddd(1), qddd(2)});    

end

%% verify numerically using random values

% N_func_2p_analytic = matlabFunction(N_sym, "Vars", {q_s(1), q_s(2), qd_s(1), qd_s(2), ...
%     qdd_s(1), qdd_s(2), qddd_s(1), qddd_s(2)});

% % matlabFunction(N_sym, "Vars", {q_s(1), q_s(2), qd_s(1), qd_s(2), ...
% %     qdd_s(1), qdd_s(2), qddd_s(1), qddd_s(2)}, "File", "N_func_2p_analytic.m");
% %% generate random values and compare
% N_values = 1e1;
% q1_vec = rand(N_values, 1);
% q2_vec = rand(N_values, 1);
% qd1_vec = rand(N_values, 1);
% qd2_vec = rand(N_values, 1);
% qdd1_vec = rand(N_values, 1);
% qdd2_vec = rand(N_values, 1);
% qddd1_vec = rand(N_values, 1);
% qddd2_vec = rand(N_values, 1);
% diff_vec = zeros(N_values, 1);

% for ii = 1 : N_values
%     q1 = q1_vec(ii);
%     q2 = q2_vec(ii);
%     qd1 = qd1_vec(ii);
%     qd2 = qd2_vec(ii);
%     qdd1 = qdd1_vec(ii);
%     qdd2 = qdd2_vec(ii);
%     qddd1 = qddd1_vec(ii);
%     qddd2 = qddd2_vec(ii);
%     res_1 = N_func_2p_analytic(q1,q2,qd1,qd2,qdd1,qdd2,qddd1,qddd2);
%     res_2 = N_func_2p_sym(q1,q2,qd1,qd2,qdd1,qdd2,qddd1,qddd2)';
%     diff_vec(ii, 1) = norm(res_1-res_2);
% end
% res_1
% res_2
% mean(diff_vec)
% N_func_2p_sym(q1,q2,qd1,qd2,qdd1,qdd2,qddd1,qddd2)



















