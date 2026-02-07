% THIS ALL IS FOR THE DOUBLE PENDULUM

clear all;
close all;
clc;

NB = 2;
Nact = 2;
m_v = 1;
l_v = 1;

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


% computing dM/dt, hard coded for the double pendulum
dM_dt = diff(D_s, q_s(1)) * qd_s(1) + diff(D_s, q_s(2)) * qd_s(2);
dM_dt = simplify(dM_dt, 'Steps', 20);
dCe_dt = diff(Ce_s, q_s(1)) * qd_s(1) + diff(Ce_s, q_s(2)) * qd_s(2) + ...
   diff(Ce_s, qd_s(1)) * qdd_s(1) + diff(Ce_s, qd_s(2)) * qdd_s(2);
dG_dt = jacobian(G_s, q_s) * qd_s; % check if a transpose is required
dC_dt = dCe_dt * qd_s + Ce_s * qdd_s + dG_dt;
dC_dt = simplify(dC_dt, 'Steps', 20);

dM_dt_func = matlabFunction(dM_dt, "Vars", {q_s, qd_s, qdd_s, qddd_s});
dC_dt_func = matlabFunction(dC_dt, "Vars", {q_s, qd_s, qdd_s, qddd_s});

% obtaining the function that was obtained using symbolic from the first step
dt_pL_pxd_func_corr = generate_p1_sym(@mass_func_2p, @cor_func_2p, @gravity_func_2p);

%% verifying numerically p1
q_v = rand(NB, 1);
qd_v = rand(NB, 1);
qdd_v = rand(NB, 1);
qddd_v = rand(NB, 1);
qdddd_v = rand(NB, 1);
x_v = [q_v; qd_v];
xd_v = [qd_v; qdd_v];
xdd_v = [qdd_v; qddd_v];
xddd_v = [qddd_v; qdddd_v];
k_v = 2;
[p1_ana] = N_p1_analytic(D_func, C_func, dM_dt_func, dC_dt_func, ...
   q_v, qd_v, qdd_v, qddd_v);
p1_sym_full = dt_pL_pxd_func_corr(k_v, x_v, xd_v, xdd_v, xddd_v);
norm(p1_ana - p1_sym_full)

%%
