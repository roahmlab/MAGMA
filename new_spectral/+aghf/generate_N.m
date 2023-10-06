% Generates and stores analytic N for a pendulum
function generate_N(NB, Nact, m_v, l_v, mass_func, cor_func, gravity_func, fp_store)
    % This was designed for when NB=Nact. Not sure what will happen otherwise.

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

rhs_ini = "matlabFunction(N_sym, ""Vars"", '{";
rhs_end = "}, ""File""," + " "" " +  fp_store + " "") ";

mid_part = "";
init_char = ["q_s", "qd_s", "qdd_s", "qddd_s"];
for ii = 1 : length(init_char)
    for jj = 1 : NB
        mid_part = mid_part + init_char(ii) + "(" + num2str(jj) + "),";
    end
end
mid_part = mid_part(1 : end-1); % to remove final comma
rhs_string = rhs_ini + mid_part + rhs_end;
eval(rhs_string);

end
