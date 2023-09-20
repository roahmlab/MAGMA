function [dxdt] = single_pendulum_dynamics(t, x, u, time_u, m_v, l_v, g_v)
    q = x(1);
    qd = x(2);
    u_curr = interp1(time_u, u, t);
    qdd = (-g_v/l_v) * cos(q) + (u_curr / m_v * l_v^2);
    dxdt = [qd; qdd];
end
