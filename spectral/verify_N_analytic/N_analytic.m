function [N, p1, p2, p3, p4, pL_pxd] = N_analytic(D_func, C_e_func, G_func, ...
        p_Dqd_pq_func, ...
        p_Ce_qd_pq_func, ...
        p_Ce_qd_pqd_func, ...
        p_G_pq_func, ...
        p_D_inv_qd_pq_func, ...
        p_DT_Dqd_pq_func, ...
        q, qd, qdd, qddd)

    % D_func(q), C_e_func(q, qd), G_func(q) are function handles
    % q, qd are column vectors

    % For the manipulator equation D(q) * qdd + C_e_func(q, qd) * qd + G(q) = B*u
    % Inside this function we will use a similar expression of the manip equation:
    % D(q) * qdd + C(q, qd) = B * u
    % C = C_e(q, qd) + G(q)
    % dC_dt = 

    C = C_e_func(q, qd) * qd + G_func(q);
    D = D_func(q);
    
    dD_dt = p_Dqd_pq_func(q, qd);

    dDTD_dt = p_DT_Dqd_pq_func(q, qd);

    dC_dt = p_Ce_qd_pq_func(q, qd) * qd + p_Ce_qd_pqd_func(q, qd) * qdd + p_G_pq_func(q) * qd;

    pC_pqd = p_Ce_qd_pqd_func(q, qd);
    d_invD_dt = p_D_inv_qd_pq_func(q, qd);

    % p11 = ((D' * D) \ (dD_dt' * D + D' * dD_dt) ) * (qdd + D\C);
    % p12 = qddd + d_invD_dt * C + D \ dC_dt;
    % p1 = p11 + p12;

%     p11 = dD_dt' * D * qdd;
%     p12 = D' * dD_dt * qdd;
%     p13 = D' * D * qddd;
%     p14 = dD_dt' * C;
%     p15 = D' * dC_dt;
%     p1 = (D' * D) \ (p11 + p12 + p13 + p14 + p15);

    %% New formulation just using d/dt(D'*D)
    p11 = dDTD_dt*qdd;
    p12 = (D' * D) * qddd;
    p13 = dD_dt * C;
    p14 = D' * dC_dt;

    p1 = p11 + p12 + p13 + p14;


    %%
    p2 = - (D' * D) \ (pC_pqd' * C);

    % p3 = - ((D' * D) \ C' * pC_pqd)';
    % p3 = - ((D' * D) \ (C' * pC_pqd)' );
    % p3 = - ((D' * D) \ (C' * pC_pqd')'  );
    % p3 = - (D'*D) \ (D \ pC_pqd) * D * C;
    p3 = - (D * D') \ (pC_pqd' * C);
    
    % There is a problem here, see pages 9, 10, 11

    p4 = - 2 * (D' * D) \ (pC_pqd' * D * qdd);
    
    N = p1 + p2 + p3 + p4;
    % HARD CODED FOR THE DOUBLE PENDULUM
    pL_pxd = [0; 0; (D' * D) * (qdd + D \ C)];

    % constructing riemannian G
    % n_dim = length(q);
    % G = blkdiag(k*eye(n_dim), D' * D);
    % xdot = [qd; qdd];
    % Fd = [qd; -D \ C];
    % dL_dxd = G * (xdot - Fd);

end