% HARD CODED FOR THE DOUBLE PENDULUM
function [N, p1, p2, p3, p4] = N_analytic_v2(D_func, C_func, ...
    D_dot_func, C_dot_func, p_Ce_qd_pqd_func, pFd_px_func, ...
    q, qd, qdd, qddd)
    
    D = D_func(q);
    C = C_func(q, qd);

    pC_pqd = p_Ce_qd_pqd_func(q, qd);
    p1 = N_p1_analytic(D_func, C_func, D_dot_func, C_dot_func, q, qd, qdd, qddd);
    % because of M(.) we only take the last two
    p1 = p1(3:4);
    % p1 = p1 * 2; % why x2 only this term?

    p2 = - (D' * D) \ (pC_pqd' * C);
    % p3 = - ((D' * D) \ C' * pC_pqd)';
    % p3 = - ((D' * D) \ (C' * pC_pqd)' );
    % p3 = - ((D' * D) \ (C' * pC_pqd')'  );
    % p3 = - (D'*D) \ (D \ pC_pqd) * D * C;
    p3 = - (D * D') \ (pC_pqd' * C);
    
%     pFd_px_func = matlabFunction(pFd_px_sym, "Vars", {k_sym, q(1), q(2), qd(1), qd(2), ...
%     qdd(1), qdd(2), qddd(1), qddd(2)});
    
%     p4 = - 2 .* (D' * D) \ ( (D \ pC_pqd).' * (D.' * D) * qdd ); % unsimplified
    % p4 = - 2 .* (D' * D) \ ( (D \ pC_pqd).' * (D.' * D) * qdd ); % unsimplified
    p4 = - 2 .* ( (D' * D) \ (pC_pqd' * D * qdd) );  % simplified
    % p4 = p4 * 4; % Why *4???

    N = p1 + p2 + p3 + p4;
end