function dxdt = pino_dynamics(tau, x, u, time_u,urdf_filename)
    %time_u  --  array of times that inputs are applied at
    %tau - time that the ode solver inputs
    %x - (N_x x 1) array state from ode solver
    %u - N_u x N_t array of inputs from trajectory optimization
    %time_u - N_t x 1 vector of time stamps input is applied at
    %urdf_filename - name of URDF used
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