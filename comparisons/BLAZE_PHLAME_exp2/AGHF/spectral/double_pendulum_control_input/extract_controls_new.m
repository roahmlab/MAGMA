function u = extract_controls_new(Q, mass_func, cor_func, gravity_func, l_v, m_v, Nact, NB)
    n_samples = size(Q, 1);
    u = zeros(n_samples, Nact);

    for ii = 1 : n_samples
        q = Q(ii, 1 : NB).';
        qd = Q(ii, NB + 1 : 2 * NB).';
        qdd = Q(ii, 2 * NB + 1 : 3 * NB).';
        [F_bar_inv, F_d] = get_F_bar_inv_F_d(q, qd, mass_func, cor_func, gravity_func, l_v, m_v);
        xd = [qd; qdd];
        u_all = F_bar_inv * (xd - F_d);
        u(ii, :) = u_all(NB + 1 : end);
    end
end