
function [F_bar_inv, F_d] = get_F_bar_inv_F_d(q, qd, mass_func, cor_func, gravity_func, l_v, m_v)
    % this code assumes a fully actuated system
    n = length(q);
    M_matrix = mass_func(m_v, l_v, q);
    C = cor_func(m_v, l_v, q, qd);
    g = gravity_func(m_v, l_v, q); %gravity vector
    F_bar_inv = blkdiag(eye(n), M_matrix);

    % x2 = qd;
    % x1 = q;
    % F_d = [x2; (-g_v / l_v) * cos(x1)];
    F_d = [qd; M_matrix \ (-C * qd - g)];
end