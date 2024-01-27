function dxdt = ode_fwd_integrate(t, x, U_sol, time_u, urdf_fn)
    NB = size(x, 1) / 2;
    q = x( 1 : NB );
    qd = x( NB + 1 : 2 * NB);
    u_curr = interp1(time_u, U_sol.', t).';z
    qdd = differentiate_FDab_mex(which(urdf_fn), q, qd, u_curr);
    dxdt = [qd; qdd];
end