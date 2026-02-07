function dxdt = pendulum_dynamics(tau, x, u, time_u, m_v, l_v, mass_func, cor_func, gravity_func)
    n = length(x) / 2;
    q = x(1 : n);
    qd = x(n+1 : 2*n);
    M = mass_func(m_v, l_v, q);
    C = cor_func(m_v, l_v, q, qd);
    g = gravity_func(m_v, l_v, q); %gravity vector

    if ~isempty(u)
        u_curr = interp1(time_u, u', tau)';
    else
        u_curr = 0;
    end

    qdd = M \ (u_curr - C*qd -g);
    dxdt = [qd; qdd];

end