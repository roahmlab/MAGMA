% HARD CODED FOR THE DOUBLE PENDULUM
function [N] = N_analytic_proto(D_func, C_func, ...
    D_dot_func, C_dot_func, p_Ce_qd_pqd_func, ...
    q, qd, qdd, qddd)

    n = length(q);
    D = D_func(q);
    C = C_func(q, qd);

    pC_pqd = p_Ce_qd_pqd_func(q, qd);
    p1 = N_p1_analytic(D_func, C_func, D_dot_func, C_dot_func, q, qd, qdd, qddd);
    % because of M(.) we only take the last two
    p1 = p1(n + 1 : 2 * n);
    % p1 = p1 * 2; % why x2 only this term?

    p2 = - (D' * D) \ (pC_pqd' * C);
    p3 = p2;
    % p3 = - (D * D') \ (pC_pqd' * C);
    
    p4 = - 2 .* ( (D' * D) \ (pC_pqd' * D * qdd) );  % simplified

    N = p1 + p2 + p3 + p4;
end