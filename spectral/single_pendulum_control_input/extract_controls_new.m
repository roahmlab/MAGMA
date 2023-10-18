% hard coded for the single pendulum
function [U_full] = extract_controls_new(q1, q1_d, q1_dd, mass_func, cor_func, gravity_func, l_v, m_v, Nact, NB)
    U_full = zeros(length(q1), Nact);
    % q1, q1_d, q1_dd are column vectors
    % for now a for loop...
    for ii = 1 : length(q1)
        q = q1(ii);
        qd = q1_d(ii);
        qdd = q1_dd(ii);
        [F_bar_inv, F_d] = get_F_bar_inv_F_d(q, qd, mass_func, cor_func, gravity_func, l_v, m_v);
        xd = [qd; qdd];
        u_all = F_bar_inv * (xd - F_d);
        U_full(ii, :) = u_all(NB + 1 : end);
    end
end