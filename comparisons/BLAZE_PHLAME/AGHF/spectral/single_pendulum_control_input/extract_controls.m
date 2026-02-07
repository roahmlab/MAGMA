function [U_full] = extract_controls(sol, int_grids, t_stack, m_v, l_v, g_v, nx, ...
    mass_func, cor_func, gravity_func)

    % hard coded for single pendulum
    tpoints_new = int_grids;
    T = t_stack(end);
    % budrift = zeros(1, tpoints_new);
    bufull = zeros(nx, tpoints_new);
    tnew = linspace(-1 , T, tpoints_new);
    p = zeros(nx, tpoints_new);

    for ii = 1 : nx
        p(ii, :) = spline(t_stack, sol(ii, :), tnew);
    end
    
    t0 = 0;
    x_state_init = p(:, 1);

    NB = nx / 2;
    q_0 = x_state_init(1 : NB);
    qd_0 = x_state_init(NB + 1 : 2 * NB);

    [~, drift0] = get_F_bar_inv_F_d(q_0, qd_0, mass_func, cor_func, gravity_func, l_v, m_v);
    dp = [drift0 diff(p.') .'/ (2 * T / (tpoints_new - 1))];

    for ii = 1 : tpoints_new
        q = p(1 : NB, ii);
        qd = p(NB + 1 : 2 * NB, ii);
        [F_bar_inv, drift] = get_F_bar_inv_F_d(q, qd, mass_func, cor_func, gravity_func, l_v, m_v);
        bufull(:, ii) = F_bar_inv * ( dp(:, ii) - drift );
    end
    U_full = interp1(tnew, bufull', t_stack);
    U_full = U_full';
end

% function [F_bar_inv, F_d] = get_F_bar_inv_F_d(q, qd, mass_func, cor_func, gravity_func, l_v, m_v)
%     % this code assumes a fully actuated system
%     n = length(q);
%     M_matrix = mass_func(m_v, l_v, q);
%     C = cor_func(m_v, l_v, q, qd);
%     g = gravity_func(m_v, l_v, q); %gravity vector
%     F_bar_inv = blkdiag(eye(n), M_matrix);

%     % x2 = qd;
%     % x1 = q;
%     % F_d = [x2; (-g_v / l_v) * cos(x1)];
%     F_d = [qd; M_matrix \ (-C * qd - g)];
% end