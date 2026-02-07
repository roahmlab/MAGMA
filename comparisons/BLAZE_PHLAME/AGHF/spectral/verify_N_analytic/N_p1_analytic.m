function [p1_ana] = N_p1_analytic(D_func, C_func, D_dot_func, C_dot_func, ...
    q, qd, qdd, qddd)
    % q, qd, qdd, qddd: column vectors of dimension n

    n = length(q);
    p1_ana = zeros(2*n, 1);

    if isa(q(1), "sym")
        p1_ana = sym(p1_ana);
    end

    D = D_func(q);
    C = C_func(q, qd);
    D_dot = D_dot_func(q, qd);
    C_dot = C_dot_func(q, qd, qdd);
    
    p11 = D_dot * D * qdd;
    p12 = D * D_dot * qdd;
    p13 = D * D * qddd;
    p14 = D_dot * C;
    p15 = D * C_dot;
    
    p1_ana(n+1 : 2*n) = (D*D) \ (p11 + p12 + p13 + p14 + p15);
    % the 2* exists because our lagrangian does not have 1/2 in front
    p1_ana = 2 * p1_ana;
end