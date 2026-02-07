function dxdt = pino_dynamics(tau, x, u, time_u,urdf_filename)
    %time_u  --  array of times that inputs are applied at
    N = length(x) / 2;
    q = x(1 : N);
    qd = x(N+1 : 2*N);
    
    if ~isempty(u)
        u_curr = interp1(time_u, u', tau)';
    else
        u_curr = 0;
    end

    qdd = FD_ABA_mex(urdf_filename, q, qd, u_curr);
    dxdt = [qd; qdd];

end