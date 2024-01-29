function dxdt = ode_fwd_int_spline(t, x, urdf_fn, pp_spline)
    NB = size(x, 1) / 2;
    q = x( 1 : NB );
    qd = x( NB + 1 : 2 * NB);
    % u_curr = interp1(time_u, U_sol.', t).';
    u_curr = ppval(pp_spline, t); % returns a column vector
    qdd = differentiate_FDab_mex(which(urdf_fn), q, qd, u_curr);
    dxdt = [qd; qdd];
end