function [u_all, u_real] = extract_point_control(x, xd, NB, mass_func, ...
    cor_func, gravity_func, l_v, m_v)
    q = x( 1 : NB );
    qd = x( NB + 1 : 2 * NB );
    % qdd = xd ( NB + 1 : 2 * NB);
    [F_bar_inv, Fd] = get_F_bar_inv_F_d(q, qd, mass_func, cor_func, ...
        gravity_func, l_v, m_v);
    u_all = F_bar_inv * (xd - Fd);
    u_real = u_all(NB + 1 : end, :);
end