function dxdt = ode_fwd_integrate_ana_u(t, y, x, xd, cheb_x, time_u, urdf_fn)
%forward integrates a trajectory obtained from the AGHF using the chebyshev
%node evaulations of our trajectory (x, xd) and uses an the AGHF control
%extraction formula to get the input to the system

    global qdd_g t_g u_g
    NB = size(y, 1) / 2;
    q = y( 1 : NB );
    qd = y( NB + 1 : 2 * NB);
    x_mat_i = apply_func_to_vector(cheb_x, t);

    for ii = 1 : 2 * NB
        X_t( ii, : ) = x_mat_i * chebinterp( x( :, ii ) );
        Xd_t( ii, : ) = x_mat_i * chebinterp( xd( :, ii ) );
    end

    [F_bar_inv, Fd] = AGHF_Fbar_inv_Fd_pinocchio(which(urdf_fn), ...
    X_t(1:NB), X_t(NB+1:2*NB), Xd_t(1:NB), Xd_t(NB+1:2*NB));

%     if t >= -0.15 && t <= 0.1
    
    u_all = F_bar_inv * (Xd_t - Fd); % non-admissible controls
    u_real = u_all( NB + 1 : end, :); % admissible controls    
    qdd = differentiate_FDab_mex(which(urdf_fn), q, qd, u_real);
    

    u_g = [u_g, u_real];
    qdd_g = [qdd_g,qdd];
    t_g = [t_g, t];
    dxdt = [qd; qdd];
end