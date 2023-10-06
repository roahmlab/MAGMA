% we generate the N(.) function using the analytical function derived
% and the symbolic function that we generated earlier: D(q), C_e(q, qd)
% G(q)

NB = 3;
Nact = 3;
m_v = 1;
l_v = 1;

% Generate symbolically the functions required by N_analytic_proto
q_s = sym('q_s', [NB, 1], 'real');
qd_s = sym('qd_s', [NB, 1], 'real');
qdd_s = sym('qdd_s', [NB, 1], 'real');
qddd_s = sym('qddd_s', [NB, 1], 'real');

D_func = @(q) mass_func(m_v, l_v, q);
Ce_func = @(q, qd) cor_func(m_v, l_v, q, qd);
G_func = @(q) gravity_func(m_v, l_v, q);

D_s = D_func(q_s);
Ce_s = Ce_func(q_s, qd_s);
G_s = G_func(q_s);
C_s = Ce_s * qd_s + G_s;
C_func = matlabFunction(C_s, "Vars", {q_s, qd_s, qdd_s, qddd_s});

% compute dM_dt
dM_dt = 0;
for ii = 1 : NB
    curr_comp = diff(D_s, q_s(ii)) * qd_s(ii);
    curr_comp = simplify(curr_comp);
    dM_dt = dM_dt + curr_comp;
end

% Compute dCe_dt
dCe_dt = 0;
for ii = 1 : NB
    c1 = simplify( diff(Ce_s, q_s(ii)) * qd_s(ii) );
    c2 = simplify( diff(Ce_s, qd_s(ii)) * qdd_s(ii) );
    dCe_dt = dCe_dt + c1 + c2;
end

% compute dG_dt
dG_dt = simplify(jacobian(G_s, q_s) * qd_s);

% compute dC_dt
dC_dt = dCe_dt * qd_s + Ce_s * qdd_s + dG_dt;
dC_dt = simplify(dC_dt);

% Computing p C / p qd
Ce_qd = Ce_func(q_s, qd_s) * qd_s; % this is what we call C(q, qd) in our math
p_Ce_qd_pqd_sym = simplify(jacobian(Ce_qd, qd_s));

% Create function handles
dM_dt_func = matlabFunction(dM_dt, "Vars", {q_s, qd_s, qdd_s, qddd_s});
dC_dt_func = matlabFunction(dC_dt, "Vars", {q_s, qd_s, qdd_s, qddd_s});
p_Ce_qd_pqd_func = matlabFunction(p_Ce_qd_pqd_sym, "Vars", {q_s, qd_s});

%%
N_sym = N_analytic_proto(D_func, C_func, ...
    dM_dt_func, dC_dt_func, p_Ce_qd_pqd_func, ...
    q_s, qd_s, qdd_s, qddd_s);
%%
N_sym = simplify(N_sym, 'Steps', 100);

%%
pause
% reshape so vectorizing works
N_sym = reshape(N_sym, [1, NB]);
% N_func = matlabFunction(N_sym, "Vars", {q_s(1), q_s(2), q_s(3), ...
%     qd_s(1), qd_s(2), qd_s(3), ...
%     qdd_s(1), qdd_s(2), qdd_s(3), ...
%     qddd_s(1), qddd_s(2), qddd_s(3)}, "File", "N_func.m");

% N_func_v1 = matlabFunction(N_sym, "Vars", {q_s(1), q_s(2), q_s(3), ...
%     qd_s(1), qd_s(2), qd_s(3), ...
%     qdd_s(1), qdd_s(2), qdd_s(3), ...
%     qddd_s(1), qddd_s(2), qddd_s(3)});



%%
a = [1; 2];
N_func(a,a,a,a,a,a,a,a,a, a,a,a)
























