% Verifying N(.) for the double pendulum using the augmented state with inputs
% Here we have corrected the dM/dt problem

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
Ce_func = @(q, qd) cor_func_2p(m_v, l_v, q, qd);
g_func = @(q) gravity_func_2p(m_v, l_v, q);

D_s = D_func(q_s);
Ce_s = Ce_func(q_s, qd_s);
g_s = g_func(q_s);
C_s = Ce_s * qd_s + g_s;
C_func = matlabFunction(C_s, "Vars", {q_s, qd_s, qdd_s, qddd_s});


% computing dM/dt, hard coded for the double pendulum
dM_dt = diff(D_s, q_s(1)) * qd_s(1) + diff(D_s, q_s(2)) * qd_s(2);
dM_dt = simplify(dM_dt, 'Steps', 20);

dCe_dt = diff(Ce_s, q_s(1)) * qd_s(1) + diff(Ce_s, q_s(2)) * qd_s(2) + ...
   diff(Ce_s, qd_s(1)) * qdd_s(1) + diff(Ce_s, qd_s(2)) * qdd_s(2);

dg_dt = jacobian(g_s, q_s) * qd_s; % check if a transpose is required

dC_dt = dCe_dt * qd_s + Ce_s * qdd_s + dg_dt;
dC_dt = simplify(dC_dt, 'Steps', 20);

dM_dt_func = matlabFunction(dM_dt, "Vars", {q_s, qd_s, qdd_s, qddd_s});
dC_dt_func = matlabFunction(dC_dt, "Vars", {q_s, qd_s, qdd_s, qddd_s});
    
% Haven't checked this math
Ce_qd = Ce_func(q_s, qd_s) * qd_s;
p_Ce_qd_pqd_sym = jacobian(Ce_qd, qd_s);
p_Ce_qd_pqd_func = matlabFunction(p_Ce_qd_pqd_sym, "Vars", {q_s, qd_s});


%% Verifying numerically
N_values = 1;
q1 = rand(N_values, 1);
q2 = rand(N_values, 1);
qd1 = rand(N_values, 1);
qd2 = rand(N_values, 1);
qdd1 = rand(N_values, 1);
qdd2 = rand(N_values, 1);
qddd1 = rand(N_values, 1);
qddd2 = rand(N_values, 1);

q = [q1; q2];
qd = [qd1; qd2];
qdd = [qdd1; qdd2];
qddd = [qddd1; qddd2];

[p1_N, p1_N_func, pL_pxd_sym, pL_pxd_func, dt_pL_pxd_func_symbolic,...
    p2_N_M_func, p4_N_func, pFd_px_func] = generate_N_parts(@mass_func_2p, @cor_func_2p, @gravity_func_2p);

%%
[N, p1_ana, p2_ana, p3_ana, p4_ana] = N_analytic_v2(D_func, C_func, ...
    dM_dt_func, dC_dt_func, p_Ce_qd_pqd_func, pFd_px_func, ...
    q, qd, qdd, qddd);

%%
size(pFd_px_func(1, q1, q2, qd1, qd2, qdd1, qdd2, qddd1, qddd2))
%% p1
p1_symbolic = p1_N_func(q1, q2, qd1, qd2, qdd1, qdd2, qddd1, qddd2);
norm(p1_ana-p1_symbolic)
%% p2
p2_N_symbolic = p2_N_M_func(0, q1, q2, qd1, qd2, qdd1, qdd2, qddd1, qddd2);
p2_N_symbolic = p2_N_symbolic(3:4);
norm(p2_ana - p2_N_symbolic)

%% p4
p4_N_symbolic = p4_N_func(0, q1, q2, qd1, qd2, qdd1, qdd2, qddd1, qddd2);
p4_N_symbolic_sym = p4_N_func(0, q_s(1), q_s(2), qd_s(1), qd_s(2), qdd_s(1), qdd_s(2), qddd_s(1), qddd_s(2));
[~, ~, ~, ~, p4_ana_sym] = N_analytic_v2(D_func, C_func, ...
    dM_dt_func, dC_dt_func, p_Ce_qd_pqd_func, pFd_px_func, ...
    q_s, qd_s, qdd_s, qddd_s);
p4_N_symbolic = p4_N_symbolic(3:4);
norm(p4_ana - p4_N_symbolic)
%%
N_symbolic_parts = p1_symbolic + 2*p2_N_symbolic  + p4_N_symbolic;
N_ana_parts = p1_ana + p2_ana + p3_ana + p4_ana;
N_symbolic = N_func_2p_sym(q1,q2,qd1,qd2,qdd1,qdd2,qddd1,qddd2).';
clc
norm(N_symbolic_parts - N_symbolic)
norm(N_ana_parts - N_symbolic)
% N
% norm(N_symbolic' - N)
% 
% 
% 
% %%
% qdddd = rand(NB, 1);
% x_v = [q; qd];
% xd_v = [qd; qdd];
% xdd_v = [qdd; qddd];
% xddd_v = [qddd; qdddd];
% k_v = 1;
% dt_pL_pxd_func_corr = generate_p1_sym(@mass_func_2p, @cor_func_2p, @gravity_func_2p);
% res = dt_pL_pxd_func_corr(k_v, x_v, xd_v, xdd_v, xddd_v);
