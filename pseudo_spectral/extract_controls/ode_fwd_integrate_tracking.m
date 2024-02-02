function dxdt = ode_fwd_integrate_tracking(t, x, U_sol, time_u, urdf_fn, X, time_x, p_pos, p_vel)
% U is aligned with time_U    
% X is aligned with time_x
% p: proportional gian

NB = size(x, 1) / 2;
q = x( 1 : NB );
qd = x( NB + 1 : 2 * NB);
u_extracted = interp1(time_u, U_sol.', t).';
x_des = interp1(time_x, X, t).';
% err = x - x_des;
err_pos = x(1:NB) - x_des(1:NB);
err_vel = x(NB+1 : 2*NB) - x_des(NB + 1 : 2*NB);

u_curr = u_extracted - p_pos * err_pos - p_vel * err_vel;

qdd = differentiate_FDab_mex(which(urdf_fn), q, qd, u_curr);
dxdt = [qd; qdd];


end